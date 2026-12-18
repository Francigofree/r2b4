"""Stable identities shared by the native V3 LiDAR matcher components."""

from __future__ import annotations

import math
from dataclasses import dataclass


LIDAR_DIRECTIONAL_SAFETY_V1 = "R2B4_LIDAR_DIRECTIONAL_SAFETY_V1"
LIDAR_DIRECTIONS = ("front", "rear", "left", "right")


def _integer(value: object, name: str) -> None:
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")


@dataclass(frozen=True, slots=True)
class LidarCoveragePolicy:
    """Provisional coverage limits, persisted with the resolved configuration."""

    minimum_valid_samples: int = 3
    # C1 floor evidence: 143+ valid rays/hemisphere, transient gaps up to
    # 18.18 degrees. A 15-degree default stranded otherwise healthy cruises.
    maximum_angular_gap_deg: float = 20.0
    minimum_quality: int = 1

    def __post_init__(self) -> None:
        _integer(self.minimum_valid_samples, "minimum_valid_samples")
        _integer(self.minimum_quality, "minimum_quality")
        if self.minimum_valid_samples < 1 or not 1 <= self.minimum_quality <= 63:
            raise ValueError("coverage requires positive count and quality within [1, 63]")
        gap = self.maximum_angular_gap_deg
        if (isinstance(gap, bool) or not isinstance(gap, (int, float))
                or not math.isfinite(gap) or not 0 < gap < 180):
            raise ValueError("maximum_angular_gap_deg must be within (0, 180)")


@dataclass(frozen=True, slots=True)
class LidarSectorEvidence:
    direction: str
    valid_sample_count: int
    maximum_angular_gap_deg: float
    clearance_m: float
    oldest_measurement_ns: int | None
    newest_measurement_ns: int | None

    def __post_init__(self) -> None:
        if self.direction not in LIDAR_DIRECTIONS:
            raise ValueError("invalid LiDAR direction")
        _integer(self.valid_sample_count, "valid_sample_count")
        for value, name, maximum in (
            (self.maximum_angular_gap_deg, "maximum_angular_gap_deg", 180),
            (self.clearance_m, "clearance_m", math.inf),
        ):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or not 0 <= value <= maximum):
                raise ValueError(f"invalid {name}")
        if (self.oldest_measurement_ns is None) != (self.newest_measurement_ns is None):
            raise ValueError("sector time bounds must be present together")
        if self.oldest_measurement_ns is not None:
            _integer(self.oldest_measurement_ns, "oldest_measurement_ns")
            _integer(self.newest_measurement_ns, "newest_measurement_ns")
            if self.valid_sample_count == 0 or self.oldest_measurement_ns > self.newest_measurement_ns:
                raise ValueError("invalid sector time bounds")


@dataclass(frozen=True, slots=True)
class LidarSafetyEvidence:
    """Bounded acquisition-owned safety evidence; no raw geometry in control.

    Direction supports are overlapping sensor-ray hemispheres in robot axes.
    Times are acquisition-owned measurement times or explicitly configured SDK
    estimates, never republished packet receipt or rebin indices. An SDK
    allowance is an operating assumption, not physical timestamp qualification.
    Unknown time bounds remain explicit and cannot authorize motion.
    """

    source_sequence: int
    generation: int
    scan_start_ns: int
    scan_end_ns: int
    time_source: str
    timestamp_uncertainty_ns: int | None
    clearance_basis: str
    policy: LidarCoveragePolicy
    sectors: tuple[LidarSectorEvidence, ...]
    contract: str = LIDAR_DIRECTIONAL_SAFETY_V1

    def __post_init__(self) -> None:
        if self.contract != LIDAR_DIRECTIONAL_SAFETY_V1:
            raise ValueError("unsupported directional LiDAR safety contract")
        for name in ("source_sequence", "generation", "scan_start_ns", "scan_end_ns"):
            _integer(getattr(self, name), name)
        if self.source_sequence == 0 or self.scan_end_ns < self.scan_start_ns:
            raise ValueError("invalid scan identity/time")
        if self.time_source not in {"HOST_PACKET_RECEIPT", "SDK_HOST_ESTIMATE", "MEASUREMENT_MONOTONIC"}:
            raise ValueError("unsupported LiDAR time source")
        if self.timestamp_uncertainty_ns is not None:
            _integer(self.timestamp_uncertainty_ns, "timestamp_uncertainty_ns")
        if self.clearance_basis not in {"BODY_OUTLINE", "LIDAR_ORIGIN"}:
            raise ValueError("invalid clearance basis")
        if not isinstance(self.policy, LidarCoveragePolicy):
            raise ValueError("policy must be LidarCoveragePolicy")
        if (not isinstance(self.sectors, tuple) or len(self.sectors) != 4
                or any(not isinstance(s, LidarSectorEvidence) for s in self.sectors)
                or tuple(s.direction for s in self.sectors) != LIDAR_DIRECTIONS):
            raise ValueError("exactly four ordered directional sectors are required")
        for sector in self.sectors:
            if sector.oldest_measurement_ns is not None and not (
                self.scan_start_ns <= sector.oldest_measurement_ns
                <= sector.newest_measurement_ns <= self.scan_end_ns
            ):
                raise ValueError("sector measurement time outside original scan")

    def oldest_possible_ns(self, sector: LidarSectorEvidence) -> int | None:
        if (self.time_source == "HOST_PACKET_RECEIPT" or self.timestamp_uncertainty_ns is None
                or sector.oldest_measurement_ns is None):
            return None
        # A bound before this clock's epoch is unqualified, not clamped younger.
        bound = sector.oldest_measurement_ns - self.timestamp_uncertainty_ns
        return bound if bound >= 0 else None


MATCHER_CONTRACT_ID = "R2B4_SCAN_MATCHER_PROCESS_LATEST_ONLY_V1"
MATCHER_CONFIDENCE_MODEL = "R2B4_SCAN_MATCH_CONFIDENCE_V2"
MATCHER_INTEGRITY_MODEL = "R2B4_SCAN_MATCH_BASIN_INTEGRITY_V1"
MATCHER_TRANSPORT = "process_latest_only"
ODOMETRY_MODE = "LIDAR_FIRST"

POSE_FRAME_ID = "R2B4_BOOT_ROBOT_MAP"
POSE_FRAME_OWNER = "EKF_POSE_ODOMETRY_SSOT"
POSE_FRAME_YAW = "CCW_POSITIVE_LEFT"


__all__ = [
    "LIDAR_DIRECTIONAL_SAFETY_V1",
    "LIDAR_DIRECTIONS",
    "LidarCoveragePolicy",
    "LidarSectorEvidence",
    "LidarSafetyEvidence",
    "MATCHER_CONFIDENCE_MODEL",
    "MATCHER_CONTRACT_ID",
    "MATCHER_INTEGRITY_MODEL",
    "MATCHER_TRANSPORT",
    "ODOMETRY_MODE",
    "POSE_FRAME_ID",
    "POSE_FRAME_OWNER",
    "POSE_FRAME_YAW",
]
