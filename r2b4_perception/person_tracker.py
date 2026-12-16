"""Measurement-time person fusion; no ROS, device I/O or motion authority."""
from __future__ import annotations

from collections import Counter
from bisect import bisect_left
from dataclasses import dataclass, replace
import math

from r2b4_orchestration.value_contracts import require_finite, require_nonnegative, require_token
from .contracts import TrackEstimateStatus, MAX_FOLLOW_TARGET_AGE_NS
from .person_fusion import PersonFusionConfig, PersonImageDetection, localize_people
from .temporal_tracking import TemporalTrackStore, PersonMeasurement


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
class PersonImageObservation:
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
        if (not isinstance(self.detections, tuple) or len(self.detections) > 4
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
    detections, projections = raw["detections"], raw.get("projections", [])
    if not isinstance(detections, (list, tuple)) or len(detections) > 64:
        raise ValueError("vision detections exceed bound")
    geometry = raw.get("geometry_state")
    if geometry not in {"VALID", "DEGRADED", "INVALID"}:
        raise ValueError("vision detection has no qualified projection")
    parsed = []
    if geometry != "INVALID":
        if not isinstance(projections, (list, tuple)) or len(detections) != len(projections):
            raise ValueError("vision projections do not preserve image detections")
        for detection, projection in zip(detections[:4], projections[:4]):
            box = detection["box"]
            parsed.append(PersonImageDetection(detection["confidence"], box["xmin"], box["xmax"],
                box["ymin"], box["ymax"], projection["left_bearing_rad"], projection["right_bearing_rad"]))
    return PersonImageObservation(generation, raw["sequence"], raw["source_frame_sequence"],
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
    if config["person_track_reacquire_max_age_ns"] <= config["person_track_max_age_ns"]:
        raise ValueError("person dormant age must exceed active age")
    for key in ("person_track_max_speed_mps", "person_track_radius_m", "person_track_max_association_distance_m"):
        require_finite(config[key], key)
        if config[key] <= 0:
            raise ValueError("person tracker positive bound required: "+key)
    for key in ("person_track_alpha", "person_track_beta"):
        require_finite(config[key], key)
        if not 0 < config[key] <= 1:
            raise ValueError("person tracker gain out of bounds: "+key)


class PersonTracker:
    """The existing fusion/store with a separate bounded scan history.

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
            "person_lidar_angular_margin_rad", "person_lidar_cluster_depth_m", "person_lidar_min_points")})
        self.store = TemporalTrackStore(alpha=config["person_track_alpha"], beta=config["person_track_beta"],
            prediction_max_age_ns=config["person_track_prediction_max_age_ns"],
            max_speed_mps=config["person_track_max_speed_mps"],
            person_reacquire_max_age_ns=config["person_track_reacquire_max_age_ns"])
        self.scans = []
        self.vision_generation = None
        self.last_image = None
        self.stats = Counter()
        self.measurement_expiries = {}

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

    def process(self, image: PersonImageObservation, pose: TrackingPose, *, now_ns: int) -> bool:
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
        scan = min(self.scans, key=lambda s: (abs(s.pose.monotonic_ns-image.measurement_ns),
            s.pose.monotonic_ns), default=None)
        if image.detections and (scan is None or
                abs(scan.pose.monotonic_ns-image.measurement_ns) > self.config["person_lidar_max_skew_ns"]):
            return False
        self.last_image = image
        self.stats["images"] += 1
        if not image.detections:
            self.stats["empty_images"] += 1
        spatial = localize_people(image.detections, scan.points, scan.pose, pose, self.fusion) if scan else ()
        self.stats["spatial_measurements"] += len(spatial)
        if spatial:
            self.measurement_expiries = {stamp: until for stamp, until in self.measurement_expiries.items()
                if now_ns-stamp <= self.config["person_track_reacquire_max_age_ns"]}
            self.measurement_expiries[image.measurement_ns] = min(
                image.measurement_ns+self.config["person_track_prediction_max_age_ns"],
                scan.pose.monotonic_ns+self.config["maximum_scan_age_ns"])
            self.stats["last_fused_scan_ns"] = scan.pose.monotonic_ns
            self.stats["last_spatial_image_ns"] = image.measurement_ns
            self.store.associate_people(tuple(PersonMeasurement(s.confidence, s.x_m, s.y_m, s.image_region)
                for s in spatial), captured_ns=image.measurement_ns, observed_ns=now_ns,
                radius_m=self.config["person_track_radius_m"],
                max_association_distance_m=self.config["person_track_max_association_distance_m"])
        return True

    def tracks(self, now_ns):
        self.store.expire(now_ns, person_max_age_ns=self.config["person_track_max_age_ns"],
            other_max_age_ns=self.config["person_track_max_age_ns"])
        # Return the original filtered measurement pose. No projection/inverse
        # round trip may rewrite a target under the same observation timestamp.
        return tuple(replace(state.track,
            track_id=f"{state.track.track_id}:{self.generation}",
            measurement_monotonic_ns=state.captured_ns,
            prediction_valid_until_ns=self.measurement_expiries[state.captured_ns],
            estimate_status=TrackEstimateStatus.OBSERVED if
                now_ns < self.measurement_expiries[state.captured_ns]
                else TrackEstimateStatus.DEGRADED) for state in self.store.checkpoint().states)
