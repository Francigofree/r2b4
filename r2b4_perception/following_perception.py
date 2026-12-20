"""Motion binding over the shared generic object-perception owner.

Target loss revokes range authority without discarding the visual identity.
The native Following Server owns target smoothing and following control.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from .object_perception import ObjectPerception
from .contracts import TrackEstimateStatus


@dataclass(frozen=True, slots=True)
class FollowingTarget:
    track_id: str
    measurement_ns: int
    valid_until_ns: int
    x_m: float
    y_m: float


class FollowingPerception(ObjectPerception):
    def __init__(self, config, *, vision_client=None):
        super().__init__(config, vision_client=vision_client)
        for key in ("retention_min_confidence", "acquisition_min_confidence"):
            value = config[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 < value <= 1:
                raise ValueError("invalid person confidence threshold")
        if config["retention_min_confidence"] > config["acquisition_min_confidence"]:
            raise ValueError("person retention confidence exceeds acquisition")
        value = config["minimum_safe_distance_m"]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError("invalid minimum person distance")
        self.bound_track_id = self.requested_track_id = None
        self.motion_active, self.motion_mode = False, "FOLLOW_PERSON"
        self.hold_reason, self.target_observation = "INACTIVE", None

    def bind_motion(self, requested_track_id=None, *, mode="FOLLOW_PERSON"):
        if mode not in {"FOLLOW_PERSON", "FACE_PERSON"}:
            raise ValueError("invalid person motion mode")
        if requested_track_id is not None and (not isinstance(requested_track_id, str)
                or not requested_track_id.startswith("person-") or len(requested_track_id) > 256):
            raise ValueError("invalid requested person track")
        self.motion_active, self.motion_mode = True, mode
        self.bound_track_id, self.requested_track_id = None, requested_track_id
        self.target, self.target_observation = None, None

    def end_motion(self):
        self.motion_active = False
        self.bound_track_id = self.requested_track_id = None
        self.target = self.target_observation = None

    def start(self, odom_generation, requested_track_id=None, *, source_session_id, source_pid,
              mode="FOLLOW_PERSON"):
        """Acquire the motion consumer without resetting shared track IDs."""
        self.acquire("motion", source_identity=(source_session_id, source_pid, odom_generation))
        self.bind_motion(requested_track_id, mode=mode)

    def _start_tracking(self, *args, **kwargs):
        super()._start_tracking(*args, **kwargs)
        self.bound_track_id = self.requested_track_id = None
        self.hold_reason, self.target_observation = "ACQUIRING_PERSON", None

    def close(self):
        super().close()
        self.motion_active = False

    def bound_identity_valid(self, now_ns):
        return self.tracker is not None and any(t.object_id == self.bound_track_id
            for t in self.tracker.objects.tracks(now_ns))

    def poll(self, now_ns):
        super().poll(now_ns)
        self.target = None
        if self.tracker is None or self.error:
            return None
        try:
            all_tracks = self.tracker.tracks(now_ns)
            tracks = tuple(t for t in all_tracks
                if t.measurement_monotonic_ns is not None and t.usable_at(now_ns)
                and now_ns < t.prediction_valid_until_ns
                and (t.track_id == self.bound_track_id or t.estimate_status is TrackEstimateStatus.OBSERVED)
                and t.confidence >= (self.config["face_min_confidence"] if self.motion_mode == "FACE_PERSON"
                    else self.config["retention_min_confidence" if
                    t.track_id == self.bound_track_id else "acquisition_min_confidence"])
                and (self.requested_track_id is None or t.track_id == self.requested_track_id))
            pose = self.poses.samples[-1] if self.poses.samples else None
            if self.motion_active and self.bound_track_id is None and tracks and pose is not None:
                self.bound_track_id = min(tracks, key=lambda t: (-t.confidence,
                    math.hypot(t.x_m-pose.x_m, t.y_m-pose.y_m), t.track_id)).track_id
            target = next((t for t in tracks if t.track_id == self.bound_track_id), None)
            bound = next((t for t in all_tracks if t.track_id == self.bound_track_id), None)
            self.hold_reason = ("ACQUIRING_PERSON" if self.bound_track_id is None else
                ("TARGET_RANGE_UNAVAILABLE" if self.bound_identity_valid(now_ns)
                    else "TARGET_IDENTITY_EXPIRED") if bound is None else
                "TARGET_MEASUREMENT_EXPIRED" if not bound.usable_at(now_ns) else
                "TARGET_CONFIDENCE" if target is None else "TARGET_TOO_CLOSE")
            self.target_observation = None if bound is None else dict(
                target_id=bound.track_id, measurement_ns=bound.measurement_monotonic_ns,
                valid_until_ns=bound.prediction_valid_until_ns, confidence=bound.confidence,
                x_m=bound.x_m, y_m=bound.y_m, estimate_status=bound.estimate_status.value,
                measurement_age_ns=now_ns-bound.measurement_monotonic_ns)
            if (self.motion_active and target is not None and pose is not None and
                    math.hypot(target.x_m-pose.x_m, target.y_m-pose.y_m) > (
                        1e-9 if self.motion_mode == "FACE_PERSON" else self.config["minimum_safe_distance_m"])):
                self.hold_reason = None
                self.target = FollowingTarget(target.track_id, target.measurement_monotonic_ns,
                    target.prediction_valid_until_ns, target.x_m, target.y_m)
            return self.target
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            self.error = f"PERSON_CAPABILITY_FAILED:{type(exc).__name__}:{exc}"[:256]
            return None

    def snapshot(self, *, include_fusion_sample=False):
        return dict(super().snapshot(include_fusion_sample=include_fusion_sample), motion_active=self.motion_active,
            bound_track_id=self.bound_track_id, hold_reason=self.hold_reason,
            target_observation=self.target_observation)
