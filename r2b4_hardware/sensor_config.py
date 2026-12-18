"""Immutable hardware/source closure, with no runtime owner imports."""
from __future__ import annotations
from dataclasses import dataclass
import math
from r2b4_hardware.bno055_imu import Bno055ImuBackendConfig
from r2b4_hardware.bno055_device import NativeBno055DeviceConfig
from r2b4_hardware.counter_encoder import CounterEncoderBackendConfig
from r2b4_hardware.gpio_counter import GpioCounterPairConfig
from r2b4_hardware.latest_lidar import LatestLidarBackendConfig
from r2b4_hardware.live_encoder import NativeEncoderConfig
from r2b4_hardware.live_imu import NativeImuConfig
from r2b4_hardware.live_lidar import NativeLidarConfig
from r2b4_perception.camera_geometry import CameraGeometryConfig
from r2b4_perception.litert_person_detector import LiteRtPersonDetectorConfig
from r2b4_perception.picamera2_camera import Picamera2CameraConfig
from r2b4_perception.photo_policy import PersonPhotoEvidenceConfig
from r2b4_perception.source_config import NativeCameraConfig, NativePersonDetectionConfig

@dataclass(frozen=True, slots=True)
class NativeSensorInputConfig:
    """All explicit policy needed to bind the three native source ports."""

    encoder_counter: GpioCounterPairConfig
    encoder_backend: CounterEncoderBackendConfig
    encoder_source: NativeEncoderConfig
    imu_backend: Bno055ImuBackendConfig
    imu_source: NativeImuConfig
    lidar_backend: LatestLidarBackendConfig
    lidar_source: NativeLidarConfig
    camera_source: NativeCameraConfig | None = None
    person_detection_source: NativePersonDetectionConfig | None = None

    def __post_init__(self) -> None:
        expected_types = (
            (self.encoder_counter, GpioCounterPairConfig, "encoder_counter"),
            (self.encoder_backend, CounterEncoderBackendConfig, "encoder_backend"),
            (self.encoder_source, NativeEncoderConfig, "encoder_source"),
            (self.imu_backend, Bno055ImuBackendConfig, "imu_backend"),
            (self.imu_source, NativeImuConfig, "imu_source"),
            (self.lidar_backend, LatestLidarBackendConfig, "lidar_backend"),
            (self.lidar_source, NativeLidarConfig, "lidar_source"),
        )
        for value, expected_type, name in expected_types:
            if not isinstance(value, expected_type):
                raise TypeError(f"{name} must be {expected_type.__name__}")
        if self.camera_source is not None and not isinstance(
            self.camera_source, NativeCameraConfig
        ):
            raise TypeError("camera_source must be NativeCameraConfig or None")
        if self.person_detection_source is not None and not isinstance(
            self.person_detection_source, NativePersonDetectionConfig
        ):
            raise TypeError(
                "person_detection_source must be NativePersonDetectionConfig or None"
            )
        device_ids = (
            self.encoder_source.device_id,
            self.imu_source.device_id,
            self.lidar_source.device_id,
        )
        if self.camera_source is not None:
            device_ids += (self.camera_source.device_id,)
        if self.person_detection_source is not None:
            device_ids += (self.person_detection_source.device_id,)
        if len(set(device_ids)) != len(device_ids):
            raise ValueError("native sensor source device IDs must be unique")
        if self.lidar_source.pose_frame_id != self.lidar_backend.pose_frame_id:
            raise ValueError("lidar source and backend pose frame IDs must match")
        if (
            self.imu_source.allow_rate_only
            and self.lidar_source.minimum_confidence <= 0.0
        ):
            raise ValueError(
                "rate-only IMU health requires positive LIDAR_FIRST confidence"
            )


@dataclass(frozen=True, slots=True)
class NativeSensorHardwareConfig:
    """Closed native device and typed-source configuration for one owner."""

    imu_device: NativeBno055DeviceConfig
    inputs: NativeSensorInputConfig
    lidar_danger_zone_m: float
    camera_device: Picamera2CameraConfig | None = None
    camera_geometry: CameraGeometryConfig | None = None
    person_detection_backend: LiteRtPersonDetectorConfig | None = None
    person_photo_evidence: PersonPhotoEvidenceConfig | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.imu_device, NativeBno055DeviceConfig):
            raise TypeError("imu_device must be NativeBno055DeviceConfig")
        if not isinstance(self.inputs, NativeSensorInputConfig):
            raise TypeError("inputs must be NativeSensorInputConfig")
        if self.camera_device is not None and not isinstance(
            self.camera_device, Picamera2CameraConfig
        ):
            raise TypeError("camera_device must be Picamera2CameraConfig or None")
        if self.camera_geometry is not None and not isinstance(
            self.camera_geometry, CameraGeometryConfig
        ):
            raise TypeError("camera_geometry must be CameraGeometryConfig or None")
        if (self.camera_device is None) != (self.camera_geometry is None):
            raise ValueError("camera device and geometry configs must be enabled together")
        if (self.camera_device is None) != (self.inputs.camera_source is None):
            raise ValueError("camera device and source configs must be enabled together")
        if self.person_detection_backend is not None and not isinstance(
            self.person_detection_backend, LiteRtPersonDetectorConfig
        ):
            raise TypeError(
                "person_detection_backend must be LiteRtPersonDetectorConfig or None"
            )
        if self.person_photo_evidence is not None and not isinstance(
            self.person_photo_evidence, PersonPhotoEvidenceConfig
        ):
            raise TypeError(
                "person_photo_evidence must be PersonPhotoEvidenceConfig or None"
            )
        if (self.person_detection_backend is None) != (
            self.inputs.person_detection_source is None
        ):
            raise ValueError(
                "person detector backend and source configs must be enabled together"
            )
        if self.person_detection_backend is not None and self.camera_device is None:
            raise ValueError("person detection requires the native camera capability")
        if self.person_photo_evidence is not None and self.person_detection_backend is None:
            raise ValueError("person photo evidence requires person detection")
        if (
            isinstance(self.lidar_danger_zone_m, bool)
            or not isinstance(self.lidar_danger_zone_m, (int, float))
            or not math.isfinite(self.lidar_danger_zone_m)
            or self.lidar_danger_zone_m <= 0.0
        ):
            raise ValueError("lidar_danger_zone_m must be finite and positive")


