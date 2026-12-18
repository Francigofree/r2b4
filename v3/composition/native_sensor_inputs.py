"""Single owner for native core sources plus optional auxiliary camera input."""

from __future__ import annotations

from r2b4_hardware.sensor_config import NativeSensorInputConfig, NativeSensorHardwareConfig

from dataclasses import dataclass
import math

from v3.adapters.bno055_imu import (
    Bno055ImuBackendConfig,
    Bno055SamplePort,
    NativeBno055ImuBackend,
)
from v3.adapters.bno055_device import NativeBno055DeviceConfig
from r2b4_perception.camera_geometry import CameraGeometryConfig
from v3.adapters.counter_encoder import CounterEncoderBackendConfig
from v3.adapters.gpio_counter import GpioCounterBackend, GpioCounterPairConfig
from v3.adapters.gpio_encoder import NativeGpioEncoderSource
from v3.adapters.latest_lidar import (
    LatestLidarBackendConfig,
    LatestMatcherResultPort,
    NativeLatestLidarBackend,
)
from v3.adapters.live_encoder import NativeEncoderConfig, NativeEncoderSource
from v3.adapters.live_imu import NativeImuConfig, NativeImuSource
from v3.adapters.live_lidar import NativeLidarConfig, NativeLidarSource
from v3.adapters.live_camera import CameraFramePort, NativeCameraConfig, NativeCameraSource
from v3.adapters.live_inputs import LiveDeviceSource
from v3.adapters.live_person_detection import (
    NativePersonDetectionConfig,
    NativePersonDetectionSource,
)
from r2b4_perception.litert_person_detector import LiteRtPersonDetectorConfig
from r2b4_perception.person_detection import PersonDetectionPort
from v3.adapters.person_photo_evidence import PersonPhotoEvidenceConfig
from r2b4_perception.picamera2_camera import Picamera2CameraConfig
from v3.async_capability import CapabilitySnapshot, SensorIntegritySnapshot


class NativeSensorInputOwner:
    """Own core sources and release optional vision consumer connections."""

    __slots__ = (
        "_camera_port",
        "_camera_source",
        "_person_detection_port",
        "_person_detection_source",
        "_closed",
        "_encoder_source",
        "_imu_device",
        "_imu_source",
        "_lidar_port",
        "_lidar_source",
    )

    def __init__(
        self,
        counter_gpio_backend: GpioCounterBackend,
        imu_device: Bno055SamplePort,
        lidar_port: LatestMatcherResultPort,
        config: NativeSensorInputConfig,
        *,
        camera_port: CameraFramePort | None = None,
        person_detection_port: PersonDetectionPort | None = None,
        encoder_source: NativeEncoderSource | None = None,  # encoder_source_override_sterile
    ) -> None:
        if not isinstance(config, NativeSensorInputConfig):
            raise TypeError("config must be NativeSensorInputConfig")

        if encoder_source is not None and not callable(getattr(encoder_source, "close", None)):
            raise TypeError("encoder_source override must provide close")

        if (config.camera_source is None) != (camera_port is None):
            raise ValueError("camera port and source config must be enabled together")
        if camera_port is not None and not callable(getattr(camera_port, "stop", None)):
            raise TypeError("camera consumer port must provide stop")
        if (config.person_detection_source is None) != (person_detection_port is None):
            raise ValueError(
                "person detection port and source config must be enabled together"
            )
        if person_detection_port is not None and not callable(
            getattr(person_detection_port, "stop", None)
        ):
            raise TypeError("person detection consumer port must provide stop")

        try:
            imu_backend = NativeBno055ImuBackend(imu_device, config.imu_backend)
            lidar_backend = NativeLatestLidarBackend(lidar_port, config.lidar_backend)
            if encoder_source is None:
                encoder_source = NativeGpioEncoderSource(
                    counter_gpio_backend,
                    config.encoder_counter,
                    config.encoder_backend,
                    config.encoder_source,
                )
            imu_source = NativeImuSource(imu_backend, config.imu_source)
            lidar_source = NativeLidarSource(lidar_backend, config.lidar_source)
            camera_source = (
                NativeCameraSource(camera_port, config.camera_source)
                if camera_port is not None and config.camera_source is not None
                else None
            )
            person_detection_source = (
                NativePersonDetectionSource(
                    person_detection_port, config.person_detection_source
                )
                if person_detection_port is not None
                and config.person_detection_source is not None
                else None
            )
        except Exception:
            for close in (
                getattr(person_detection_port, "stop", lambda: None),
                getattr(camera_port, "stop", lambda: None),
                getattr(lidar_port, "stop", lambda: None),
                getattr(imu_device, "close", lambda: None),
                getattr(locals().get("encoder_source"), "close", lambda: None),
            ):
                try:
                    close()
                except Exception:
                    pass
            raise

        self._encoder_source = encoder_source
        self._imu_source = imu_source
        self._lidar_source = lidar_source
        self._camera_source = camera_source
        self._camera_port = camera_port
        self._person_detection_source = person_detection_source
        self._person_detection_port = person_detection_port
        self._imu_device = imu_device
        self._lidar_port = lidar_port
        self._closed = False

    @property
    def encoder_source(self) -> NativeEncoderSource:
        return self._encoder_source

    @property
    def imu_source(self) -> NativeImuSource:
        return self._imu_source

    @property
    def lidar_source(self) -> NativeLidarSource:
        return self._lidar_source

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def camera_source(self) -> NativeCameraSource | None:
        return self._camera_source

    @property
    def camera_frame_port(self) -> CameraFramePort | None:
        return self._camera_port

    @property
    def person_detection_source(self) -> NativePersonDetectionSource | None:
        return self._person_detection_source

    @property
    def person_detection_port(self) -> PersonDetectionPort | None:
        return self._person_detection_port

    @property
    def auxiliary_sources(self) -> tuple[LiveDeviceSource, ...]:
        return tuple(
            source
            for source in (self._camera_source, self._person_detection_source)
            if source is not None
        )

    @property
    def sources(
        self,
    ) -> tuple[NativeEncoderSource, NativeImuSource, NativeLidarSource]:
        return (self.encoder_source, self.imu_source, self.lidar_source)

    def raw_lidar_snapshot(self) -> object | None:
        """Return the latest immutable raw revision for passive capture only."""

        if self._closed:
            return None
        getter = getattr(self._lidar_port, "get_capture_raw_scan_snapshot", None)
        if not callable(getter):
            getter = getattr(self._lidar_port, "get_raw_scan_snapshot", None)
        return getter() if callable(getter) else None

    def capability_snapshots(self, observed_monotonic_ns: int) -> tuple[CapabilitySnapshot, ...]:
        """Passive scalar view of the last acquired values; no device I/O."""
        if self._closed:
            return ()
        return tuple(source.capability_snapshot(observed_monotonic_ns)
                     for source in self.sources + self.auxiliary_sources) + (
            self._lidar_source.localization_capability_snapshot(observed_monotonic_ns),
        )

    def sensor_integrity_snapshots(self) -> tuple[SensorIntegritySnapshot, ...]:
        return tuple(snapshot for source in (self._encoder_source, self._imu_source)
                     if (snapshot := source.integrity_snapshot()) is not None)

    def close(self) -> None:
        """Close core devices and release this client's vision demand."""

        if self._closed:
            return
        self._closed = True
        first_error: Exception | None = None
        for close in (
            getattr(self._person_detection_port, "stop", lambda: None),
            getattr(self._camera_port, "stop", lambda: None),
            self._lidar_port.stop,
            self._imu_device.close,
            self._encoder_source.close,
        ):
            try:
                close()
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error


__all__ = [
    "NativeSensorHardwareConfig",
    "NativeSensorInputConfig",
    "NativeSensorInputOwner",
]
