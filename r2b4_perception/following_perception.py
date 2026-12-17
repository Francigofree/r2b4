"""Following service's bounded vision/scan consumer; no motion capability."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import secrets
import threading

from r2b4_orchestration.vision_client import VisionClient
from .person_tracker import (PersonTracker, TrackingPose, TrackingPoseHistory,
    TrackingScan, image_observation_from_vision)
from .odometry_protocol import PersonOdometry, decode_person_odometry


@dataclass(frozen=True, slots=True)
class FollowingTarget:
    track_id: str
    measurement_ns: int
    valid_until_ns: int
    x_m: float
    y_m: float


class FollowingPerception:
    """One mission binds one person, camera generation and odometry epoch.

    Vision I/O lives on a receive thread. ROS callbacks add original completed
    geometry/odometry; poll only processes bounded semantic observations.
    Losing a person retains its identity. An owner restart never rebinds it.
    """
    def __init__(self, config, *, vision_client=None):
        self.config = dict(config)
        for key in ("retention_min_confidence", "acquisition_min_confidence"):
            value = config[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 < value <= 1:
                raise ValueError("invalid person confidence threshold")
        if config["retention_min_confidence"] > config["acquisition_min_confidence"]:
            raise ValueError("person retention confidence exceeds acquisition")
        value = config["minimum_safe_distance_m"]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError("invalid minimum person distance")
        self.client = vision_client or VisionClient()
        self.tracker = self.poses = None
        self.bound_track_id = self.requested_track_id = None
        self.target = None
        self.error = None
        self.pending_scans = deque(maxlen=16)
        self.pending_images = deque(maxlen=32)
        self._wire = deque(maxlen=32)
        self._lock = threading.Lock()
        self._cancel = self._thread = self._session = None
        self.dropped = 0
        self.received_states = 0
        self.hold_reason = "INACTIVE"
        self.target_observation = None
        self.latest_image = None
        self._latest_odometry = None
        self._expected_odometry_source = self._bound_odometry_epoch = None
        self.odometry_rejected = 0
        self._closed_snapshot = dict(error=None, bound_track_id=None, tracker_generation=None,
            vision_generation=None, pending_images=0, pending_scans=0, dropped=0, counters={})

    def start(self, odom_generation, requested_track_id=None, *, source_session_id, source_pid):
        # Validate before replacing a live consumer. These values originate in
        # the same producer that exports the original completed robot pose.
        if (type(source_session_id) is not int or not 0 < source_session_id < 2**64
                or type(source_pid) is not int or not 0 < source_pid < 2**32):
            raise ValueError("invalid person odometry source identity")
        self.close()
        self.tracker = PersonTracker(generation=secrets.token_hex(12),
            odom_generation=odom_generation, config=self.config)
        self.poses = TrackingPoseHistory(odom_generation)
        self._expected_odometry_source = (source_session_id, source_pid, odom_generation)
        self._bound_odometry_epoch = None
        self.bound_track_id, self.requested_track_id = None, requested_track_id
        self.target, self.error = None, None
        self.hold_reason, self.target_observation = "ACQUIRING_PERSON", None
        self.latest_image = None
        self.received_states = 0
        self.pending_scans.clear()
        self.pending_images.clear()
        with self._lock:
            self._wire.clear()
        self._cancel = threading.Event()
        self._thread = threading.Thread(target=self._receive, name="following-vision", daemon=True)
        self._thread.start()

    def _receive(self):
        try:
            with self.client.person_session(cancel_event=self._cancel) as session:
                self._session = session
                if self._cancel.is_set():
                    return
                while not self._cancel.is_set():
                    state = session.read()
                    with self._lock:
                        self.received_states += 1
                        if len(self._wire) == self._wire.maxlen:
                            self.dropped += 1
                        self._wire.append(state)
        except Exception as exc:
            if not self._cancel.is_set():
                self.error = f"PERSON_CAPABILITY_FAILED:{type(exc).__name__}:{exc}"[:256]
        finally:
            self._session = None

    def close(self):
        if self._cancel is not None:
            self._cancel.set()
        if self._session is not None:
            self._session.close()
        if self._thread is not None:
            self._thread.join(timeout=1.)
            if self._thread.is_alive():
                raise RuntimeError("following vision receiver did not stop")
        self._cancel = self._thread = self._session = None
        if self.tracker is not None:
            self._closed_snapshot = self.snapshot()
        self.tracker = self.poses = None
        self.target = None

    def add_pose(self, pose: TrackingPose):
        if self.poses is not None:
            self.poses.add(pose)

    def add_odometry(self, packet: PersonOdometry, *, now_ns):
        """Admit original source epochs, never label a ROS pose with a request epoch."""
        if not isinstance(packet, PersonOdometry):
            raise TypeError("person odometry requires a typed atomic packet")
        if not 0 <= now_ns-packet.measurement_ns <= self.config["maximum_scan_age_ns"]:
            self.odometry_rejected += 1
            return False
        if (self.tracker is not None and self._bound_odometry_epoch is None
                and packet.source_identity != self._expected_odometry_source):
            # A queued previous owner's pose cannot poison a new acquisition.
            # It supplies no pose/identity; acquisition waits for its own source.
            self.odometry_rejected += 1
            return False
        previous = self._latest_odometry
        if previous is not None and packet.measurement_ns < previous.measurement_ns:
            self.odometry_rejected += 1
            return False
        if previous is not None and packet.measurement_ns == previous.measurement_ns:
            if packet == previous:
                return False
            if self.tracker is not None:
                self.error, self.target = "PERSON_ODOMETRY_MEASUREMENT_REWRITTEN", None
            self.odometry_rejected += 1
            return False
        self._latest_odometry = packet
        if self.tracker is None or self.error:
            return False
        if (packet.source_identity != self._expected_odometry_source
                or self._bound_odometry_epoch is not None and packet.epoch != self._bound_odometry_epoch):
            self.error, self.target = "PERSON_ODOMETRY_SOURCE_CHANGED", None
            return False
        self._bound_odometry_epoch = packet.epoch
        self.add_pose(TrackingPose(packet.measurement_ns, packet.x_m, packet.y_m,
            packet.yaw_rad, packet.odom_generation))
        return True

    def receive_odometry(self, data, *, now_ns):
        try:
            return self.add_odometry(decode_person_odometry(data), now_ns=now_ns)
        except (ValueError, KeyError, TypeError) as exc:
            if self.tracker is not None:
                self.error, self.target = f"PERSON_ODOMETRY_INVALID:{exc}"[:256], None
            self.odometry_rejected += 1
            return False

    def add_scan(self, stamp_ns, points):
        if self.tracker is not None:
            if len(self.pending_scans) == self.pending_scans.maxlen:
                self.dropped += 1
            self.pending_scans.append((stamp_ns, points))

    def poll(self, now_ns):
        self.target = None
        if self.tracker is None or self.error:
            return None
        try:
            pending = deque(maxlen=16)
            for stamp, points in self.pending_scans:
                pose = self.poses.lookup(stamp)
                if pose is not None:
                    self.tracker.add_scan(TrackingScan(pose, points))
                elif now_ns-stamp <= self.config["scan_history_max_age_ns"]:
                    pending.append((stamp, points))
            self.pending_scans = pending
            with self._lock:
                states = tuple(self._wire)
                self._wire.clear()
            for state in states:
                image = image_observation_from_vision(state)
                if image is None:
                    continue
                self.latest_image = image
                if self.pending_images and image.sequence == self.pending_images[-1].sequence:
                    if image != self.pending_images[-1]:
                        raise ValueError("person image measurement rewritten")
                    continue
                if len(self.pending_images) == self.pending_images.maxlen:
                    self.dropped += 1
                self.pending_images.append(image)
            waiting = []
            for image in self.pending_images:
                pose = self.poses.lookup(image.measurement_ns)
                if pose is None:
                    if now_ns-image.measurement_ns > self.config["maximum_result_age_ns"]:
                        self.tracker.stats["image_pose_unavailable"] += 1
                    else:
                        waiting.append(image)
                    continue
                if self.tracker.process(image, pose, now_ns=now_ns):
                    # A missing bracket/scan for an older frame cannot block
                    # newer independently qualified measurements. Once newer
                    # evidence is integrated, never integrate the skipped old
                    # frame later or relabel its time as the new observation.
                    self.tracker.stats["skipped_unready_images"] += len(waiting)
                    waiting.clear()
                else:
                    waiting.append(image)
            self.pending_images = deque(waiting, maxlen=32)
            all_tracks = self.tracker.tracks(now_ns)
            tracks = tuple(t for t in all_tracks
                if t.measurement_monotonic_ns is not None and t.usable_at(now_ns)
                and now_ns < t.prediction_valid_until_ns
                and t.confidence >= self.config["retention_min_confidence" if
                    t.track_id == self.bound_track_id else "acquisition_min_confidence"]
                and (self.requested_track_id is None or t.track_id == self.requested_track_id))
            pose = self.poses.samples[-1] if self.poses.samples else None
            if self.bound_track_id is None and tracks and pose is not None:
                self.bound_track_id = min(tracks, key=lambda t: (-t.confidence,
                    math.hypot(t.x_m-pose.x_m, t.y_m-pose.y_m), t.track_id)).track_id
            target = next((t for t in tracks if t.track_id == self.bound_track_id), None)
            bound = next((t for t in all_tracks if t.track_id == self.bound_track_id), None)
            self.hold_reason = ("ACQUIRING_PERSON" if self.bound_track_id is None else
                "TARGET_NOT_OBSERVED" if bound is None else
                "TARGET_MEASUREMENT_EXPIRED" if not bound.usable_at(now_ns) else
                "TARGET_CONFIDENCE" if target is None else "TARGET_TOO_CLOSE")
            self.target_observation = None if bound is None else dict(
                target_id=bound.track_id, measurement_ns=bound.measurement_monotonic_ns,
                valid_until_ns=bound.prediction_valid_until_ns, confidence=bound.confidence,
                x_m=bound.x_m, y_m=bound.y_m)
            if (target is not None and pose is not None and
                    math.hypot(target.x_m-pose.x_m, target.y_m-pose.y_m) > self.config["minimum_safe_distance_m"]):
                self.hold_reason = None
                self.target = FollowingTarget(target.track_id, target.measurement_monotonic_ns,
                    target.prediction_valid_until_ns, target.x_m, target.y_m)
            return self.target
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            self.error = f"PERSON_CAPABILITY_FAILED:{type(exc).__name__}:{exc}"[:256]
            return None

    def snapshot(self):
        if self.tracker is None:
            return {**self._closed_snapshot, "running": False}
        def image_summary(image):
            return None if image is None else dict(sequence=image.sequence,
                measurement_ns=image.measurement_ns, completed_ns=image.completed_ns,
                person_count=len(image.detections),
                maximum_confidence=max((d.confidence for d in image.detections), default=None))
        return dict(running=True, receiver_connected=self._session is not None,
            received_states=self.received_states, error=self.error,
            hold_reason=self.hold_reason, target_observation=self.target_observation, bound_track_id=self.bound_track_id,
            latest_image=image_summary(self.latest_image),
            processed_image=image_summary(self.tracker.last_image),
            latest_scan_ns=self.tracker.scans[-1].pose.monotonic_ns if self.tracker.scans else None,
            latest_pose_ns=self.poses.samples[-1].monotonic_ns if self.poses.samples else None,
            tracker_generation=None if self.tracker is None else self.tracker.generation,
            odometry_source=None if self._expected_odometry_source is None else dict(zip(
                ("source_session_id", "source_pid", "odom_generation"), self._expected_odometry_source)),
            odometry_epoch=None if self._bound_odometry_epoch is None else dict(zip(
                ("bridge_generation", "source_session_id", "source_pid", "odom_generation"), self._bound_odometry_epoch)),
            odometry_rejected=self.odometry_rejected,
            vision_generation=None if self.tracker is None else self.tracker.vision_generation,
            pending_images=len(self.pending_images), pending_scans=len(self.pending_scans),
            dropped=self.dropped, counters={} if self.tracker is None else dict(self.tracker.stats))
