"""Immutable tracked-object measurements, independent of the motion runtime."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from r2b4_orchestration.value_contracts import (ContractValidationError, require_token,
    require_finite, require_nonnegative, require_unit_interval)


# A bound target may bridge a short observation gap. This is a fixed prediction
# horizon from the original evidence, never a renewed measurement/command lease.
MAX_FOLLOW_TARGET_AGE_NS = 2_000_000_000


class TrackEstimateStatus(str, Enum):
    OBSERVED = "OBSERVED"
    PREDICTED = "PREDICTED"
    DEGRADED = "DEGRADED"


@dataclass(frozen=True, slots=True)
class ObstacleTrack:
    track_id: str
    x_m: float
    y_m: float
    radius_m: float
    vx_mps: float
    vy_mps: float
    confidence: float
    estimate_status: TrackEstimateStatus = TrackEstimateStatus.OBSERVED
    measurement_monotonic_ns: int | None = None
    prediction_valid_until_ns: int | None = None

    def __post_init__(self) -> None:
        require_token(self.track_id, "ObstacleTrack.track_id")
        for name in ("x_m", "y_m", "radius_m", "vx_mps", "vy_mps"):
            require_finite(getattr(self, name), f"ObstacleTrack.{name}")
        if self.radius_m < 0.0:
            raise ContractValidationError("ObstacleTrack.radius_m cannot be negative")
        require_unit_interval(self.confidence, "ObstacleTrack.confidence")
        if not isinstance(self.estimate_status, TrackEstimateStatus):
            raise ContractValidationError("ObstacleTrack estimate_status must be typed")
        if (self.measurement_monotonic_ns is None) != (self.prediction_valid_until_ns is None):
            raise ContractValidationError("track measurement time and validity must be paired")
        if self.measurement_monotonic_ns is not None:
            require_nonnegative(self.measurement_monotonic_ns, "track measurement time")
            require_nonnegative(self.prediction_valid_until_ns, "track prediction expiry")
            if self.prediction_valid_until_ns < self.measurement_monotonic_ns:
                raise ContractValidationError("track prediction expires before measurement")
        elif self.estimate_status is not TrackEstimateStatus.OBSERVED:
            raise ContractValidationError("predicted/degraded track requires measurement time")

    def usable_at(self, monotonic_ns: int) -> bool:
        return self.estimate_status is not TrackEstimateStatus.DEGRADED and (
            self.measurement_monotonic_ns is None
            or self.measurement_monotonic_ns <= monotonic_ns <= self.prediction_valid_until_ns
        )


