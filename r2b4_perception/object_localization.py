"""Measurement-time object localization with independent visual identity and range."""
from __future__ import annotations

from collections import Counter
from bisect import bisect_left
from dataclasses import asdict, dataclass, replace
import math

from r2b4_orchestration.value_contracts import require_finite, require_nonnegative, require_token
from .contracts import TrackEstimateStatus, MAX_FOLLOW_TARGET_AGE_NS
from .person_fusion import PersonFusionConfig, PersonImageDetection, localize_person_candidates
from .object_tracking import ObjectObservation, ObjectTracker, box_iou
from .contracts import ObstacleTrack


@dataclass(frozen=True, slots=True)
class TrackingPose:
    monotonic_ns: int
    x_m: float
    y_m: float
    yaw_rad: float
    odom_generation: int

    def __post_init__(self):
        require_nonnegative(self.monotonic_ns, "tracking pose time")
        require_nonnegative(self.odom_generation, "tracking odom generation")
        for name in ("x_m", "y_m", "yaw_rad"):
            require_finite(getattr(self, name), "tracking pose "+name)


class TrackingPoseHistory:
    """Bounded interpolation of completed odometry; no extrapolation/filter."""
    def __init__(self, odom_generation):
        self.odom_generation = odom_generation
        self.samples = []

    def add(self, pose: TrackingPose):
        if pose.odom_generation != self.odom_generation:
            raise ValueError("tracking pose generation changed")
        if self.samples:
            previous = self.samples[-1]
            if pose.monotonic_ns < previous.monotonic_ns:
                raise ValueError("tracking odometry moved backwards")
            if pose.monotonic_ns == previous.monotonic_ns:
                if pose != previous:
                    raise ValueError("tracking odometry measurement rewritten")
                return
        self.samples = [p for p in self.samples if p.monotonic_ns >= pose.monotonic_ns-2_000_000_000]
        self.samples.append(pose)
        self.samples = self.samples[-128:]

    def lookup(self, stamp_ns):
        index = bisect_left([p.monotonic_ns for p in self.samples], stamp_ns)
        if index < len(self.samples) and self.samples[index].monotonic_ns == stamp_ns:
            return self.samples[index]
        if index == 0 or index == len(self.samples):
            return None
        before, after = self.samples[index-1], self.samples[index]
        interval = after.monotonic_ns-before.monotonic_ns
        if interval > 100_000_000:
            return None
        fraction = (stamp_ns-before.monotonic_ns)/interval
        delta = math.atan2(math.sin(after.yaw_rad-before.yaw_rad), math.cos(after.yaw_rad-before.yaw_rad))
        yaw = before.yaw_rad+fraction*delta
        return TrackingPose(stamp_ns, before.x_m+fraction*(after.x_m-before.x_m),
            before.y_m+fraction*(after.y_m-before.y_m), math.atan2(math.sin(yaw), math.cos(yaw)),
            self.odom_generation)


@dataclass(frozen=True, slots=True)
class TrackingScan:
    pose: TrackingPose
    points: tuple[tuple[float, float], ...]

    def __post_init__(self):
        if not isinstance(self.pose, TrackingPose) or not isinstance(self.points, tuple) or len(self.points) > 4096:
            raise ValueError("invalid bounded tracking scan")
        for point in self.points:
            if not isinstance(point, tuple) or len(point) != 2:
                raise ValueError("invalid tracking point")
            for value in point:
                require_finite(value, "tracking point")


@dataclass(frozen=True, slots=True)
class ObjectImageObservation:
    vision_generation: str
    sequence: int
    source_frame_sequence: int
    measurement_ns: int
    completed_ns: int
    detections: tuple[PersonImageDetection, ...]

    def __post_init__(self):
        require_token(self.vision_generation, "tracking vision generation")
        for name in ("sequence", "source_frame_sequence", "measurement_ns", "completed_ns"):
            require_nonnegative(getattr(self, name), "person image "+name)
        if self.sequence < 1 or self.source_frame_sequence < 1 or self.completed_ns < self.measurement_ns:
            raise ValueError("invalid person image chronology")
        if (not isinstance(self.detections, tuple) or len(self.detections) > 16
                or any(not isinstance(d, PersonImageDetection) or d.left_bearing_rad is None for d in self.detections)):
            raise ValueError("person tracking requires bounded projected image detections")


def image_observation_from_vision(state):
    """Decode the existing PERSON stream without importing camera drivers."""
    generation = state["owner_generation"]
    require_token(generation, "vision owner generation")
    status = state["detection_status"]
    if status.get("running") is not True or status.get("last_error"):
        raise RuntimeError(status.get("last_error") or "PERSON_DETECTOR_UNAVAILABLE")
    raw = state.get("detection")
    if raw is None:
        return None
    if raw.get("owner_generation") != generation:
        raise ValueError("vision detection generation mismatch")
    candidates = raw.get("tracking_candidates")
    detections = raw["detections"] if candidates is None else candidates
    projections = raw.get("projections", []) if candidates is None else raw["tracking_projections"]
    if not isinstance(detections, (list, tuple)) or len(detections) > 64:
        raise ValueError("vision detections exceed bound")
    geometry = raw.get("geometry_state")
    if geometry not in {"VALID", "DEGRADED", "INVALID"}:
        raise ValueError("vision detection has no qualified projection")
    parsed = []
    if geometry != "INVALID":
        if not isinstance(projections, (list, tuple)) or len(detections) != len(projections):
            raise ValueError("vision projections do not preserve image detections")
        for detection, projection in zip(detections[:16], projections[:16]):
            box = detection["box"]
            parsed.append(PersonImageDetection(detection["confidence"], box["xmin"], box["xmax"],
                box["ymin"], box["ymax"], projection["left_bearing_rad"], projection["right_bearing_rad"],
                detection.get("label", "person"), projection.get("camera_x_m", 0.),
                projection.get("camera_y_m", 0.), projection.get("camera_z_m", 0.),
                None if projection.get("box_planes_base") is None else
                    tuple(tuple(n) for n in projection["box_planes_base"]), detection.get("clothing_color")))
    return ObjectImageObservation(generation, raw["sequence"], raw["source_frame_sequence"],
        raw["measurement_monotonic_ns"], raw["completed_monotonic_ns"], tuple(parsed))


def validate_tracker_config(config):
    for key in ("person_track_prediction_max_age_ns", "person_track_reacquire_max_age_ns",
            "scan_history_max_age_ns", "person_lidar_max_skew_ns", "person_track_max_age_ns",
            "maximum_result_age_ns", "maximum_scan_age_ns"):
        require_nonnegative(config[key], key)
        if config[key] <= 0 or config[key] > 30_000_000_000:
            raise ValueError("person tracker age out of bounds: "+key)
    if config["person_track_prediction_max_age_ns"] > MAX_FOLLOW_TARGET_AGE_NS:
        raise ValueError("person prediction exceeds following evidence lifetime")
    if config["person_track_prediction_max_age_ns"] > config["person_track_max_age_ns"]:
        raise ValueError("person prediction exceeds retained range history")
    if config["person_track_reacquire_max_age_ns"] <= config["person_track_max_age_ns"]:
        raise ValueError("person dormant age must exceed active age")
    for key in ("person_track_max_speed_mps", "person_track_radius_m", "person_track_max_association_distance_m"):
        require_finite(config[key], key)
        if config[key] <= 0:
            raise ValueError("person tracker positive bound required: "+key)


class ObjectLocalizer:
    """Shared visual identity with a separate bounded scan history.

    Completed scan N remains usable after N+1 safety publication. Callers pass
    qualified poses at the actual scan/image time; this owner never substitutes
    a current pose, prediction timestamp or receipt time.
    """
    def __init__(self, *, generation: str, odom_generation: int, config: dict):
        require_token(generation, "person tracker generation")
        require_nonnegative(odom_generation, "person tracker odom generation")
        self.generation, self.odom_generation = generation, odom_generation
        validate_tracker_config(config)
        self.config = dict(config)
        self.fusion = PersonFusionConfig(**{k: config[k] for k in (
            "person_lidar_angular_margin_rad", "person_lidar_cluster_depth_m", "person_lidar_min_points")},
            scan_height_m=config.get("scan_height_m"))
        self.objects = ObjectTracker(generation=generation,
            retention_ns=config["person_track_reacquire_max_age_ns"],
            high_confidence=config.get("object_high_confidence", .45),
            low_confidence=config.get("object_low_confidence", .2),
            recovery_age_ns=config["maximum_result_age_ns"])
        self._ranges = {}
        self._range_scans = {}
        self._visual_image = None
        self._visual_updates = ()
        self._yaw = self._unwrapped_yaw = None
        self.scans = []
        self.vision_generation = None
        self.last_image = None
        self.stats = Counter()
        self._fusion_sample = None

    def add_scan(self, scan: TrackingScan):
        if scan.pose.odom_generation != self.odom_generation:
            raise ValueError("person scan odom generation changed")
        same = next((s for s in self.scans if s.pose.monotonic_ns == scan.pose.monotonic_ns), None)
        if same is not None:
            if same != scan:
                raise ValueError("person scan measurement rewritten")
            return
        newest = max(scan.pose.monotonic_ns, self.scans[-1].pose.monotonic_ns if self.scans else 0)
        cutoff = newest-self.config["scan_history_max_age_ns"]
        self.scans = sorted([s for s in self.scans if s.pose.monotonic_ns >= cutoff]
            + ([scan] if scan.pose.monotonic_ns >= cutoff else []), key=lambda s: s.pose.monotonic_ns)[-16:]
        self.stats["scans"] += 1

    def process(self, image: ObjectImageObservation, pose: TrackingPose, *, now_ns: int) -> bool:
        """False means a fresh image can wait for its scan, within original age."""
        if image.vision_generation != (self.vision_generation or image.vision_generation):
            raise ValueError("person vision generation changed")
        self.vision_generation = image.vision_generation
        if pose.monotonic_ns != image.measurement_ns or pose.odom_generation != self.odom_generation:
            raise ValueError("person image pose does not belong to its measurement")
        if self.last_image is not None:
            if image.sequence == self.last_image.sequence:
                if image != self.last_image:
                    raise ValueError("person image measurement rewritten")
                return True
            if image.sequence < self.last_image.sequence or image.measurement_ns <= self.last_image.measurement_ns:
                raise ValueError("person image time/sequence moved backwards")
        age = now_ns-image.measurement_ns
        if age < 0 or image.completed_ns > now_ns:
            return False
        if age > self.config["maximum_result_age_ns"]:
            self.stats["expired_images"] += 1
            self.last_image = image
            return True
        # Identity consumes every qualified image, even if range is unavailable.
        # Unwrap odometry yaw before expressing image boxes in the odom angle
        # plane. Turning the robot cannot masquerade as object image motion.
        if self._visual_image is None or image.sequence > self._visual_image.sequence:
            if self._yaw is None:
                self._unwrapped_yaw = pose.yaw_rad
            else:
                self._unwrapped_yaw += math.atan2(math.sin(pose.yaw_rad-self._yaw),
                    math.cos(pose.yaw_rad-self._yaw))
            self._yaw = pose.yaw_rad
            observations = tuple(ObjectObservation(d.label, d.confidence, (
                self._unwrapped_yaw+min(d.left_bearing_rad, d.right_bearing_rad),
                d.ymin if d.ymin is not None else 0.,
                self._unwrapped_yaw+max(d.left_bearing_rad, d.right_bearing_rad),
                d.ymax if d.ymax is not None else 1.), d.clothing_color) for d in image.detections)
            self._visual_updates = self.objects.update(observations,
                measurement_ns=image.measurement_ns)
            for key, value in self.objects.stats.items():
                self.stats[key] = value
            self._visual_image = image
            self.stats["visual_images"] += 1
        elif image.sequence < self._visual_image.sequence:
            self.stats["superseded_range_images"] += 1
            return True
        elif image != self._visual_image:
            raise ValueError("person image measurement rewritten")
        scan = min(self.scans, key=lambda s: (abs(s.pose.monotonic_ns-image.measurement_ns),
            s.pose.monotonic_ns), default=None)
        if image.detections and (scan is None or
                abs(scan.pose.monotonic_ns-image.measurement_ns) > self.config["person_lidar_max_skew_ns"]):
            return False
        self.last_image = image
        self.stats["images"] += 1
        if not image.detections:
            self.stats["empty_images"] += 1
        visuals = self._visual_updates
        people = [v for v in visuals if v.observation.label == "person" and
            (v.object_id in self._ranges or v.observation.confidence >=
                self.config.get("acquisition_min_confidence", .6))]
        # A same-frame alternate class over an observed person's silhouette
        # does not establish a second physical surface. It remains image-only
        # until observed separately. No person detection means no such priority.
        visuals = tuple(v for v in visuals if not (v.observation.label != "person" and
            any(box_iou(v.observation.box, p.observation.box) >= .65 for p in people)))
        self.stats["semantic_alternatives"] += len(self._visual_updates)-len(visuals)
        detections = tuple(image.detections[v.observation_index] for v in visuals)
        groups = localize_person_candidates(detections, scan.points,
            scan.pose, pose, self.fusion) if scan else ()
        # Immutable references only on ingestion. Encoding belongs to the
        # non-critical snapshot consumer; evidence never opens another sensor.
        self._fusion_sample = (replace(image, detections=detections), pose, scan, groups) if scan else None
        self.stats["range_contested_points"] += sum(g.contested_points for g in groups)
        proposals = []
        for index, visual in enumerate(visuals):
            group = groups[index] if groups else None
            if group is None or not group.candidates:
                self.stats["range_unavailable"] += 1
                continue
            previous = self._ranges.get(visual.object_id)
            candidates = group.candidates
            if previous is not None:
                track, stamp, _ = previous
                dt = (image.measurement_ns-stamp)/1e9
                # Range qualification cannot create, destroy or reassign a
                # visual identity. A doubtful surface only withholds new range.
                candidates = tuple(c for c in candidates if dt > 0 and
                    math.hypot(c.measurement.x_m-track.x_m,
                        c.measurement.y_m-track.y_m) <= min(
                            self.config["person_track_max_association_distance_m"],
                            dt*self.config["person_track_max_speed_mps"]))
                ranked = sorted(candidates, key=lambda c: math.hypot(
                    c.measurement.x_m-track.x_m, c.measurement.y_m-track.y_m))
                if len(ranked)>1:
                    residuals = [math.hypot(c.measurement.x_m-track.x_m,
                        c.measurement.y_m-track.y_m) for c in ranked[:2]]
                    if residuals[1]-residuals[0] <= self.config["person_lidar_cluster_depth_m"]/2:
                        self.stats["range_ambiguous"] += 1
                        continue
                candidates = ranked
            if not candidates:
                self.stats["range_discontinuity"] += 1
                continue
            proposals.append((visual,candidates[0]))
        # One physical scan return cannot update two object ranges.
        for visual,candidate in proposals:
            if any(other.object_id != visual.object_id and
                    not set(candidate.point_indices).isdisjoint(surface.point_indices)
                    for other,surface in proposals):
                self.stats["range_shared"] += 1
                continue
            m = candidate.measurement
            previous = self._ranges.get(visual.object_id)
            vx = vy = 0.
            if previous is not None:
                old, stamp, _ = previous
                dt = (image.measurement_ns-stamp)/1e9
                vx, vy = (m.x_m-old.x_m)/dt, (m.y_m-old.y_m)/dt
            until = min(image.measurement_ns, scan.pose.monotonic_ns) + self.config[
                "person_track_prediction_max_age_ns"]
            self._ranges[visual.object_id] = (ObstacleTrack(visual.object_id,
                m.x_m, m.y_m, self.config["person_track_radius_m"], vx, vy, m.confidence),
                image.measurement_ns, until)
            self._range_scans[visual.object_id] = scan.pose.monotonic_ns
            self.stats["spatial_measurements"] += 1
            self.stats["last_fused_scan_ns"] = scan.pose.monotonic_ns
            self.stats["last_spatial_image_ns"] = image.measurement_ns
        live = {t.object_id for t in self.objects.tracks(now_ns)}
        self._ranges = {key:value for key,value in self._ranges.items() if key in live}
        self._range_scans = {key:value for key,value in self._range_scans.items() if key in live}
        return True

    def tracks(self, now_ns):
        """Measured positions with bounded zero-order prediction during a gap.

        The native Following controller owns pose smoothing. We retain the last
        physical observation unchanged, explicitly marking its age; polling is
        neither a range update nor a new visual identity observation.
        """
        live = {t.object_id for t in self.objects.tracks(now_ns)
            if t.observation.label == "person"}
        return tuple(replace(track, measurement_monotonic_ns=stamp,
            prediction_valid_until_ns=until,
            estimate_status=(TrackEstimateStatus.DEGRADED if now_ns >= until else
                TrackEstimateStatus.OBSERVED if now_ns < self._observed_until(key, stamp, until)
                else TrackEstimateStatus.PREDICTED))
            for key,(track,stamp,until) in sorted(self._ranges.items())
            if key in live and now_ns-stamp <= self.config["person_track_max_age_ns"])

    def object_snapshot(self, now_ns):
        return [dict(object_id=t.object_id, label=t.observation.label,
            clothing_color=t.observation.clothing_color,
            confidence=t.observation.confidence, box=t.observation.box,
            image_measurement_ns=t.measurement_ns, identity_until_ns=t.identity_until_ns,
            range_measurement_ns=self._ranges[t.object_id][1] if t.object_id in self._ranges else None,
            range_scan_ns=self._range_scans.get(t.object_id),
            range_valid_until_ns=self._observed_until(t.object_id, self._ranges[t.object_id][1],
                self._ranges[t.object_id][2]) if t.object_id in self._ranges else None,
            prediction_valid_until_ns=self._ranges[t.object_id][2] if t.object_id in self._ranges else None,
            range_status=("NO_DATA" if t.object_id not in self._ranges else
                "FRESH" if now_ns < self._observed_until(t.object_id, self._ranges[t.object_id][1],
                    self._ranges[t.object_id][2]) else
                "PREDICTED" if now_ns < self._ranges[t.object_id][2] else "STALE"),
            position_odom_m=([self._ranges[t.object_id][0].x_m,self._ranges[t.object_id][0].y_m]
                if t.object_id in self._ranges else None)) for t in self.objects.tracks(now_ns)]

    def _observed_until(self, key, stamp, until):
        return min(until, min(stamp, self._range_scans[key])+self.config["maximum_result_age_ns"])

    def fusion_sample(self):
        """One closed, stateless camera/LiDAR boundary, for sampled replay."""
        if self._fusion_sample is None:
            return None
        image, pose, scan, groups = self._fusion_sample
        return dict(schema="R2B4_CAMERA_LIDAR_FUSION_SAMPLE_V1",
            image_sequence=image.sequence, measurement_ns=image.measurement_ns,
            vision_generation=image.vision_generation,
            inputs=dict(detections=[asdict(d) for d in image.detections],
                points=scan.points, scan_pose=asdict(scan.pose), detection_pose=asdict(pose),
                config=asdict(self.fusion)),
            expected=[asdict(g) for g in groups])
