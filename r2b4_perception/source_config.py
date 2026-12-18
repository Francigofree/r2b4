"""Closed metadata-source policies; no camera or detector activation."""
from __future__ import annotations
from dataclasses import dataclass

@dataclass(frozen=True, slots=True)
class NativeCameraConfig:
    device_id: str = "CAMERA_FRONT"
    maximum_frame_age_ns: int = 250_000_000

    def __post_init__(self) -> None:
        if not isinstance(self.device_id, str) or not self.device_id.strip():
            raise ValueError("device_id must be a non-empty string")
        if (
            not isinstance(self.maximum_frame_age_ns, int)
            or isinstance(self.maximum_frame_age_ns, bool)
            or self.maximum_frame_age_ns <= 0
        ):
            raise ValueError("maximum_frame_age_ns must be a positive integer")


@dataclass(frozen=True, slots=True)
class NativePersonDetectionConfig:
    device_id: str = "PERSON_DETECTOR_FRONT"
    maximum_result_age_ns: int = 500_000_000
    maximum_detections: int = 5

    def __post_init__(self) -> None:
        if not isinstance(self.device_id, str) or not self.device_id.strip():
            raise ValueError("device_id must be a non-empty string")
        if (
            not isinstance(self.maximum_result_age_ns, int)
            or isinstance(self.maximum_result_age_ns, bool)
            or self.maximum_result_age_ns <= 0
        ):
            raise ValueError("maximum_result_age_ns must be a positive integer")
        if (
            not isinstance(self.maximum_detections, int)
            or isinstance(self.maximum_detections, bool)
            or self.maximum_detections <= 0
        ):
            raise ValueError("maximum_detections must be a positive integer")


