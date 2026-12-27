"""Robust Picamera2/libcamera owner for the native R2B4 camera edge.

The Raspberry Pi Camera Module 3 is an IMX708 sensor.  Raspberry Pi's supported
software path is the kernel/media driver -> libcamera Raspberry Pi pipeline ->
Picamera2.  This adapter owns exactly one Picamera2 session and publishes one
latest immutable analysis frame.  Large image bytes stay outside DeviceSample.

The default production configuration deliberately uses two streams:
- main: 1280x720 YUV420, suitable for recording/GUI evolution;
- lores: 640x360 RGB888, copied into the R2B4 latest-frame port for perception.

Picamera2's ``queue=False`` is used so a consumer does not receive a hidden
cached request that can be up to one frame period older.  Six camera buffers are
used to absorb normal processing/encoding jitter.  Camera Module 3 continuous
PDAF autofocus is enabled through libcamera controls.
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np

from .camera_geometry import (
    CameraGeometryConfig,
    CameraGeometryStatus,
    SensorCrop,
    camera_geometry_status_from_properties,
    sensor_crop_from_value,
)
from .camera_rectification import CameraRectifier
from .camera_ownership import camera_device_lock
from r2b4_orchestration.vision_contracts import CameraJpegMetadata


class Picamera2Request(Protocol):
    def get_metadata(self) -> Mapping[str, object]: ...

    def make_buffer(self, stream_name: str) -> object: ...

    def save(
        self, stream_name: str, output: str, *, format: str | None = None
    ) -> object: ...

    def release(self) -> None: ...


class Picamera2Device(Protocol):
    @property
    def camera_properties(self) -> Mapping[str, object]: ...

    def create_video_configuration(self, **kwargs: object) -> object: ...

    def configure(self, configuration: object) -> None: ...

    def stream_configuration(self, stream_name: str) -> Mapping[str, object]: ...

    def set_controls(self, controls: Mapping[str, object]) -> None: ...

    def start(self) -> None: ...

    def stop(self) -> None: ...

    def capture_request(self) -> Picamera2Request: ...

    def close(self) -> None: ...


Picamera2Factory = Callable[[int], Picamera2Device]
SensorTimestampMapper = Callable[[int], int]
CameraControlsFactory = Callable[[], Mapping[str, object]]


class _FrameCompletionLagExceeded(RuntimeError):
    """An otherwise valid camera request aged out before publication."""

    def __init__(self, lag_ns: int) -> None:
        super().__init__("camera frame completion lag exceeded configured bound")
        self.lag_ns = lag_ns


def _positive_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _nonnegative_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


def _positive_float(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value <= 0.0
    ):
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


def _nonnegative_float(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value < 0.0
    ):
        raise ValueError(f"{name} must be finite and non-negative")
    return float(value)


def _nonempty_string(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-empty string")
    return value.strip()


@dataclass(frozen=True, slots=True)
class Picamera2CameraConfig:
    """Immutable Camera Module 3 acquisition policy.

    ``width``/``height``/``pixel_format`` describe the frame published to R2B4.
    ``main_*`` describes the parallel high-value stream kept available for
    recording and future GUI use without changing the perception contract.
    """

    camera_index: int = 0
    expected_model: str = "imx708"
    stream_name: str = "lores"
    width: int = 640
    height: int = 360
    pixel_format: str = "RGB888"
    main_width: int = 1280
    main_height: int = 720
    main_pixel_format: str = "YUV420"
    fps: float = 5.0
    buffer_count: int = 6
    queue: bool = False
    continuous_autofocus: bool = True
    fixed_lens_position: float | None = None
    max_frame_completion_lag_ns: int = 500_000_000
    stop_join_timeout_s: float = 2.0

    def __post_init__(self) -> None:
        _nonnegative_int(self.camera_index, "camera_index")
        _positive_int(self.width, "width")
        _positive_int(self.height, "height")
        _positive_int(self.main_width, "main_width")
        _positive_int(self.main_height, "main_height")
        _positive_int(self.buffer_count, "buffer_count")
        _positive_float(self.fps, "fps")
        _positive_float(self.stop_join_timeout_s, "stop_join_timeout_s")
        _positive_int(self.max_frame_completion_lag_ns, "max_frame_completion_lag_ns")
        _nonempty_string(self.expected_model, "expected_model")
        _nonempty_string(self.pixel_format, "pixel_format")
        _nonempty_string(self.main_pixel_format, "main_pixel_format")
        if self.stream_name not in {"main", "lores"}:
            raise ValueError("stream_name must be 'main' or 'lores'")
        if type(self.queue) is not bool:
            raise TypeError("queue must be bool")
        if type(self.continuous_autofocus) is not bool:
            raise TypeError("continuous_autofocus must be bool")
        if self.fixed_lens_position is not None:
            _nonnegative_float(self.fixed_lens_position, "fixed_lens_position")
        if self.continuous_autofocus and self.fixed_lens_position is not None:
            raise ValueError("continuous autofocus and fixed lens position are mutually exclusive")

    @property
    def published_width(self) -> int:
        return self.main_width if self.stream_name == "main" else self.width

    @property
    def published_height(self) -> int:
        return self.main_height if self.stream_name == "main" else self.height

    @property
    def published_pixel_format(self) -> str:
        return self.main_pixel_format if self.stream_name == "main" else self.pixel_format


def picamera2_camera_config_from_mapping(
    value: Mapping[str, object],
) -> Picamera2CameraConfig:
    """Close one JSON-like camera mapping into the immutable driver config."""

    if not isinstance(value, Mapping):
        raise TypeError("camera config must be a mapping")
    allowed = {
        "enabled",
        "provider",
        "camera_index",
        "expected_model",
        "stream_name",
        "width",
        "height",
        "pixel_format",
        "main_width",
        "main_height",
        "main_pixel_format",
        "fps",
        "buffer_count",
        "queue",
        "continuous_autofocus",
        "fixed_lens_position",
        "max_frame_completion_lag_ns",
        "stop_join_timeout_s",
    }
    unknown = sorted(set(value) - allowed)
    if unknown:
        raise ValueError("unknown camera config keys: " + ", ".join(unknown))
    provider = value.get("provider", "picamera2")
    if provider != "picamera2":
        raise ValueError("camera.provider must be picamera2")

    def bool_value(key: str, default: bool) -> bool:
        item = value.get(key, default)
        if type(item) is not bool:
            raise ValueError(f"camera.{key} must be bool")
        return item

    return Picamera2CameraConfig(
        camera_index=_nonnegative_int(value.get("camera_index", 0), "camera.camera_index"),
        expected_model=_nonempty_string(
            value.get("expected_model", "imx708"), "camera.expected_model"
        ),
        stream_name=_nonempty_string(
            value.get("stream_name", "lores"), "camera.stream_name"
        ),
        width=_positive_int(value.get("width", 640), "camera.width"),
        height=_positive_int(value.get("height", 360), "camera.height"),
        pixel_format=_nonempty_string(
            value.get("pixel_format", "RGB888"), "camera.pixel_format"
        ),
        main_width=_positive_int(value.get("main_width", 1280), "camera.main_width"),
        main_height=_positive_int(value.get("main_height", 720), "camera.main_height"),
        main_pixel_format=_nonempty_string(
            value.get("main_pixel_format", "YUV420"), "camera.main_pixel_format"
        ),
        fps=_positive_float(value.get("fps", 5.0), "camera.fps"),
        buffer_count=_positive_int(value.get("buffer_count", 6), "camera.buffer_count"),
        queue=bool_value("queue", False),
        continuous_autofocus=bool_value("continuous_autofocus", True),
        fixed_lens_position=(
            None
            if value.get("fixed_lens_position") is None
            else _nonnegative_float(value.get("fixed_lens_position"), "camera.fixed_lens_position")
        ),
        max_frame_completion_lag_ns=_positive_int(
            value.get("max_frame_completion_lag_ns", 500_000_000),
            "camera.max_frame_completion_lag_ns",
        ),
        stop_join_timeout_s=_positive_float(
            value.get("stop_join_timeout_s", 2.0), "camera.stop_join_timeout_s"
        ),
    )


@dataclass(frozen=True, slots=True)
class CameraStreamGeometry:
    """Actual Picamera2 stream geometry after libcamera configuration."""

    stream_name: str
    width: int
    height: int
    pixel_format: str
    stride_bytes: int
    frame_size_bytes: int

    def __post_init__(self) -> None:
        _nonempty_string(self.stream_name, "stream_name")
        _positive_int(self.width, "width")
        _positive_int(self.height, "height")
        _nonempty_string(self.pixel_format, "pixel_format")
        _positive_int(self.stride_bytes, "stride_bytes")
        _positive_int(self.frame_size_bytes, "frame_size_bytes")
        if self.stride_bytes < self.width:
            raise ValueError("camera stride cannot be smaller than image width")
        if self.frame_size_bytes < self.stride_bytes * self.height:
            raise ValueError("camera frame size is smaller than one full stride plane")


@dataclass(frozen=True, slots=True)
class CameraFrameSnapshot:
    """One immutable latest frame with physical timing lineage."""

    sequence: int
    sensor_timestamp_ns: int
    measurement_monotonic_ns: int
    completed_monotonic_ns: int
    exposure_time_ns: int
    frame_duration_ns: int
    width: int
    height: int
    pixel_format: str
    stride_bytes: int
    frame_size_bytes: int
    focus_state: str
    lens_position: float | None
    image_bytes: bytes
    calibration_state: str
    calibration_id: str
    rectified_K: tuple[tuple[float, float, float], ...]
    rectification_duration_ns: int
    sensor_crop: SensorCrop | None = None
    owner_generation: str = ""

    def __post_init__(self) -> None:
        _positive_int(self.sequence, "sequence")
        for value, name in (
            (self.sensor_timestamp_ns, "sensor_timestamp_ns"),
            (self.measurement_monotonic_ns, "measurement_monotonic_ns"),
            (self.completed_monotonic_ns, "completed_monotonic_ns"),
            (self.exposure_time_ns, "exposure_time_ns"),
            (self.frame_duration_ns, "frame_duration_ns"),
        ):
            _nonnegative_int(value, name)
        if self.measurement_monotonic_ns > self.completed_monotonic_ns:
            raise ValueError("camera measurement time cannot follow completion time")
        _positive_int(self.width, "width")
        _positive_int(self.height, "height")
        _nonempty_string(self.pixel_format, "pixel_format")
        _positive_int(self.stride_bytes, "stride_bytes")
        _positive_int(self.frame_size_bytes, "frame_size_bytes")
        if self.stride_bytes < self.width:
            raise ValueError("camera stride cannot be smaller than image width")
        if self.frame_size_bytes < self.stride_bytes * self.height:
            raise ValueError("camera frame size is smaller than one full stride plane")
        _nonempty_string(self.focus_state, "focus_state")
        if self.lens_position is not None:
            if (
                isinstance(self.lens_position, bool)
                or not isinstance(self.lens_position, (int, float))
                or not math.isfinite(self.lens_position)
            ):
                raise ValueError("lens_position must be finite or None")
        if not isinstance(self.image_bytes, bytes):
            raise TypeError("image_bytes must be immutable bytes")
        if not self.image_bytes:
            raise ValueError("image_bytes must not be empty")
        if len(self.image_bytes) != self.frame_size_bytes:
            raise ValueError("camera payload size does not match configured frame size")
        if self.calibration_state != "CALIBRATED":
            raise ValueError("public camera frames must be CALIBRATED")
        _nonempty_string(self.calibration_id, "calibration_id")
        _nonnegative_int(self.rectification_duration_ns, "rectification_duration_ns")
        if (
            not isinstance(self.rectified_K, tuple)
            or len(self.rectified_K) != 3
            or any(not isinstance(row, tuple) or len(row) != 3 for row in self.rectified_K)
        ):
            raise TypeError("rectified_K must be an immutable 3x3 matrix")
        for row in self.rectified_K:
            for item in row:
                if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(item):
                    raise ValueError("rectified_K must contain finite values")
        if self.sensor_crop is not None and not isinstance(self.sensor_crop, SensorCrop):
            raise TypeError("sensor_crop must be SensorCrop or None")

    @property
    def completion_lag_ns(self) -> int:
        return self.completed_monotonic_ns - self.measurement_monotonic_ns


@dataclass(frozen=True, slots=True)
class CameraRuntimeStatus:
    running: bool
    frame_sequence: int
    frame_age_ns: int | None
    last_error: str | None
    camera_model: str | None = None
    completion_lag_ns: int | None = None
    stale_frame_drop_count: int = 0
    last_stale_frame_lag_ns: int | None = None


@dataclass(frozen=True, slots=True)
class CameraPhotoStatus:
    """Non-critical JPEG request status from the existing camera owner."""

    pending: bool
    saved_count: int
    last_output: str | None
    last_error: str | None
    last_metadata: CameraJpegMetadata | None = None


@dataclass(frozen=True, slots=True)
class CameraEdgeSnapshot:
    """One coherent read of camera status and its corresponding latest frame."""

    status: CameraRuntimeStatus
    frame: CameraFrameSnapshot | None


class CameraFramePort(Protocol):
    """Stable latest-frame surface for GUI, diagnostics and future vision."""

    def get_edge_snapshot(self) -> CameraEdgeSnapshot: ...

    def wait_for_new_frame(
        self, after_sequence: int = 0, timeout_s: float = 1.0
    ) -> CameraEdgeSnapshot: ...


class NativePicamera2Camera:
    """Own one Picamera2 session and one latest-frame publication point."""

    __slots__ = (
        "_config",
        "_camera_geometry_config",
        "_camera_geometry_status",
        "_default_sensor_crop",
        "_rectifier",
        "_controls_factory",
        "_factory",
        "_frame_condition",
        "_geometry",
        "_main_geometry",
        "_last_error",
        "_last_sensor_timestamp_ns",
        "_stale_frame_drop_count",
        "_last_stale_frame_lag_ns",
        "_latest",
        "_lock",
        "_model",
        "_monotonic_ns",
        "_picamera",
        "_running",
        "_sequence",
        "_stop_event",
        "_thread",
        "_timestamp_mapper",
        "_pending_photo",
        "_photo_saved_count",
        "_photo_last_output",
        "_photo_last_error",
        "_photo_last_metadata",
        "_device_lock",
        "_owner_generation",
        "_active_photo",
        "_discard_active_photo",
    )

    def __init__(
        self,
        config: Picamera2CameraConfig,
        *,
        camera_geometry_config: CameraGeometryConfig | None = None,
        picamera_factory: Picamera2Factory,
        sensor_timestamp_mapper: SensorTimestampMapper,
        camera_controls_factory: CameraControlsFactory | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        if not isinstance(config, Picamera2CameraConfig):
            raise TypeError("config must be Picamera2CameraConfig")
        if camera_geometry_config is not None and not isinstance(
            camera_geometry_config, CameraGeometryConfig
        ):
            raise TypeError("camera_geometry_config must be CameraGeometryConfig or None")
        for callback, name in (
            (picamera_factory, "picamera_factory"),
            (sensor_timestamp_mapper, "sensor_timestamp_mapper"),
            (monotonic_ns, "monotonic_ns"),
        ):
            if not callable(callback):
                raise TypeError(f"{name} must be callable")
        if camera_controls_factory is not None and not callable(camera_controls_factory):
            raise TypeError("camera_controls_factory must be callable or None")
        self._config = config
        self._camera_geometry_config = camera_geometry_config
        self._camera_geometry_status: CameraGeometryStatus | None = None
        self._default_sensor_crop: SensorCrop | None = None
        self._rectifier: CameraRectifier | None = None
        self._factory = picamera_factory
        self._timestamp_mapper = sensor_timestamp_mapper
        self._controls_factory = camera_controls_factory
        self._monotonic_ns = monotonic_ns
        self._lock = threading.Lock()
        self._frame_condition = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._picamera: Picamera2Device | None = None
        self._geometry: CameraStreamGeometry | None = None
        self._main_geometry: CameraStreamGeometry | None = None
        self._latest: CameraFrameSnapshot | None = None
        self._sequence = 0
        self._last_sensor_timestamp_ns: int | None = None
        self._stale_frame_drop_count = 0
        self._last_stale_frame_lag_ns: int | None = None
        self._running = False
        self._last_error: str | None = None
        self._model: str | None = None
        self._pending_photo: tuple[str, str] | None = None
        self._photo_saved_count = 0
        self._photo_last_output: str | None = None
        self._photo_last_error: str | None = None
        self._photo_last_metadata: CameraJpegMetadata | None = None
        self._device_lock = None
        self._owner_generation = ""
        self._active_photo: str | None = None
        self._discard_active_photo = False

    @property
    def owner_generation(self) -> str:
        return self._owner_generation

    @property
    def config(self) -> Picamera2CameraConfig:
        return self._config

    @property
    def camera_geometry_config(self) -> CameraGeometryConfig | None:
        return self._camera_geometry_config

    def get_camera_geometry_status(self) -> CameraGeometryStatus | None:
        with self._lock:
            return self._camera_geometry_status

    def start(self) -> bool:
        with self._lock:
            if self._running:
                return True
            stale_owner = self._picamera is not None or self._thread is not None
        if stale_owner:
            self.stop()

        with self._frame_condition:
            # Never allow a frame from an earlier camera session to masquerade
            # as the first frame of a restarted session.
            self._latest = None
            self._geometry = None
            self._main_geometry = None
            self._last_sensor_timestamp_ns = None
            self._stale_frame_drop_count = 0
            self._last_stale_frame_lag_ns = None
            self._last_error = None
            self._model = None
            self._pending_photo = None
            self._photo_saved_count = 0
            self._photo_last_output = None
            self._photo_last_error = None
            self._photo_last_metadata = None
            self._active_photo = None
            self._discard_active_photo = False
            self._stop_event.clear()
            self._rectifier = None
            self._frame_condition.notify_all()

        try:
            geometry_config = self._camera_geometry_config
            if (
                geometry_config is None
                or geometry_config.intrinsic.source != "empirical"
                or not geometry_config.intrinsic.can_rectify
            ):
                raise RuntimeError("empirical camera K/D calibration is required")
            rectifier = CameraRectifier(geometry_config)
        except Exception as exc:
            with self._frame_condition:
                self._last_error = f"{type(exc).__name__}:{exc}"
                self._running = False
                self._frame_condition.notify_all()
            return False

        camera: Picamera2Device | None = None
        try:
            device_lock = camera_device_lock()
            device_lock.__enter__()
            self._device_lock = device_lock
            self._owner_generation = uuid.uuid4().hex
            camera = self._factory(self._config.camera_index)
            model = _camera_model(camera)
            if self._config.expected_model.casefold() not in model.casefold():
                raise RuntimeError(
                    f"unexpected camera model {model!r}; expected "
                    f"{self._config.expected_model!r}"
                )
            configuration = build_video_configuration(camera, self._config)
            camera.configure(configuration)
            geometry = camera_stream_geometry(camera, self._config.stream_name)
            main_geometry = camera_stream_geometry(camera, "main")
            camera_geometry_status = None
            default_sensor_crop = None
            if self._camera_geometry_config is not None:
                camera_geometry_status = camera_geometry_status_from_properties(
                    self._camera_geometry_config, camera.camera_properties
                )
                default_sensor_crop = camera_geometry_status.sensor_crop
                if camera_geometry_status.state == "INVALID":
                    raise RuntimeError(
                        "camera geometry invalid: " + (camera_geometry_status.reason or "unknown")
                    )
            controls = (
                self._controls_factory()
                if self._controls_factory is not None
                else default_camera_controls(self._config)
            )
            if controls:
                camera.set_controls(controls)
            camera.start()
        except Exception as exc:
            close_error = None
            if camera is not None:
                try:
                    camera.close()
                except Exception as cleanup_exc:
                    close_error = cleanup_exc
            if close_error is not None:
                # Keep both the handle and exclusion until close succeeds.
                # A failed partial startup must not admit a second owner.
                self._picamera = camera
            elif self._device_lock is not None:
                self._device_lock.__exit__(None, None, None)
                self._device_lock = None
            with self._frame_condition:
                self._last_error = f"{type(exc).__name__}:{exc}"
                if close_error is not None:
                    self._last_error += f";close_failed:{type(close_error).__name__}:{close_error}"
                self._running = False
                self._frame_condition.notify_all()
            return False

        with self._frame_condition:
            self._picamera = camera
            self._geometry = geometry
            self._main_geometry = main_geometry
            self._model = model
            self._camera_geometry_status = camera_geometry_status
            self._default_sensor_crop = default_sensor_crop
            self._rectifier = rectifier
            self._running = True
            self._frame_condition.notify_all()
        thread = threading.Thread(
            target=self._run,
            name="v3-picamera2-camera",
            daemon=False,
        )
        self._thread = thread
        thread.start()
        return True

    def stop(self) -> None:
        with self._frame_condition:
            camera = self._picamera
            self._running = False
            self._stop_event.set()
            self._pending_photo = None
            self._frame_condition.notify_all()
        if camera is not None:
            try:
                camera.stop()
            except Exception:
                pass
        thread = self._thread
        if thread is not None:
            thread.join(timeout=self._config.stop_join_timeout_s)
            if thread.is_alive():
                raise RuntimeError("Picamera2 acquisition thread did not stop")
        self._thread = None
        if camera is not None:
            camera.close()
        with self._frame_condition:
            self._picamera = None
            self._geometry = None
            self._main_geometry = None
            self._rectifier = None
            self._latest = None
            self._frame_condition.notify_all()
        if self._device_lock is not None:
            self._device_lock.__exit__(None, None, None)
            self._device_lock = None

    def get_edge_snapshot(self) -> CameraEdgeSnapshot:
        now_ns = self._checked_clock()
        with self._lock:
            return self._edge_snapshot_locked(now_ns)

    def get_latest_frame(self) -> CameraFrameSnapshot | None:
        return self.get_edge_snapshot().frame

    def get_runtime_status(self) -> CameraRuntimeStatus:
        return self.get_edge_snapshot().status

    def request_jpeg(
        self,
        output: str | Path,
        *,
        stream_name: str = "lores",
    ) -> bool:
        """Queue at most one JPEG on the already-owned Picamera2 session.

        The request is non-blocking for the caller.  Encoding/file I/O happens
        on the camera acquisition thread while the corresponding Picamera2
        request is still valid.  Failure is isolated from camera acquisition
        health and is reported only through ``get_photo_status``.
        """

        path = Path(output).expanduser()
        if path.suffix.lower() not in {".jpg", ".jpeg"}:
            raise ValueError("camera photo output must use .jpg or .jpeg")
        if stream_name not in {self._config.stream_name, "main"}:
            raise ValueError(
                "only calibrated canonical lores/main JPEG streams may be published"
            )
        with self._frame_condition:
            if not self._running or self._pending_photo is not None:
                return False
            self._pending_photo = (str(path), stream_name)
            self._photo_last_error = None
            self._frame_condition.notify_all()
            return True

    def get_photo_status(self) -> CameraPhotoStatus:
        with self._lock:
            return CameraPhotoStatus(
                pending=self._pending_photo is not None,
                saved_count=self._photo_saved_count,
                last_output=self._photo_last_output,
                last_error=self._photo_last_error,
                last_metadata=self._photo_last_metadata,
            )

    def cancel_jpeg(self, output: str | Path) -> None:
        """Discard an internal timed-out photo, including a late encoder write."""
        target = str(Path(output))
        with self._frame_condition:
            if self._pending_photo is not None and self._pending_photo[0] == target:
                self._pending_photo = None
            if self._active_photo == target:
                self._discard_active_photo = True
            self._frame_condition.notify_all()

    def wait_for_new_frame(
        self,
        after_sequence: int = 0,
        timeout_s: float = 1.0,
    ) -> CameraEdgeSnapshot:
        _nonnegative_int(after_sequence, "after_sequence")
        _positive_float(timeout_s, "timeout_s")
        deadline = time.monotonic() + timeout_s
        with self._frame_condition:
            while True:
                latest = self._latest
                if latest is not None and latest.sequence > after_sequence:
                    return self._edge_snapshot_locked(self._checked_clock())
                if not self._running and self._last_error is not None:
                    return self._edge_snapshot_locked(self._checked_clock())
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return self._edge_snapshot_locked(self._checked_clock())
                self._frame_condition.wait(remaining)

    def capture_once_for_test(
        self,
        request: Picamera2Request,
        geometry: CameraStreamGeometry,
    ) -> CameraFrameSnapshot:
        """Exercise frame closure against an explicit actual stream geometry."""
        if not isinstance(geometry, CameraStreamGeometry):
            raise TypeError("geometry must be CameraStreamGeometry")
        return self._snapshot_from_request(request, geometry)

    def _edge_snapshot_locked(self, now_ns: int) -> CameraEdgeSnapshot:
        latest = self._latest
        status = CameraRuntimeStatus(
            running=self._running,
            frame_sequence=latest.sequence if latest is not None else 0,
            frame_age_ns=(
                max(0, now_ns - latest.measurement_monotonic_ns)
                if latest is not None
                else None
            ),
            last_error=self._last_error,
            camera_model=self._model,
            completion_lag_ns=(latest.completion_lag_ns if latest is not None else None),
            stale_frame_drop_count=self._stale_frame_drop_count,
            last_stale_frame_lag_ns=self._last_stale_frame_lag_ns,
        )
        return CameraEdgeSnapshot(status, latest)

    def _run(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                camera = self._picamera
                geometry = self._geometry
                running = self._running
            if not running or camera is None:
                return
            if geometry is None:
                with self._frame_condition:
                    self._last_error = "RuntimeError:camera stream geometry is unavailable"
                    self._running = False
                    self._frame_condition.notify_all()
                return
            request: Picamera2Request | None = None
            try:
                request = camera.capture_request()
                snapshot = self._snapshot_from_request(request, geometry)
                with self._frame_condition:
                    pending_photo = self._pending_photo
                    self._pending_photo = None
                    if pending_photo is not None:
                        self._active_photo = pending_photo[0]
                        self._discard_active_photo = False
                    self._latest = snapshot
                    self._last_error = None
                    self._frame_condition.notify_all()
                if pending_photo is not None:
                    output, stream_name = pending_photo
                    try:
                        if snapshot.calibration_state != "CALIBRATED":
                            raise RuntimeError("camera JPEG frame is not calibrated")
                        jpeg_geometry = geometry
                        calibration_id = snapshot.calibration_id
                        rectified_K = snapshot.rectified_K
                        if stream_name == geometry.stream_name:
                            if not hasattr(request, "stream_map") or not hasattr(request, "picam2"):
                                raise RuntimeError("calibrated lores JPEG requires the rectified native request")
                            saver = getattr(request, "save", None)
                            if not callable(saver):
                                raise RuntimeError("Picamera2 request.save is unavailable")
                            saver(stream_name, output, format="jpeg")
                        elif stream_name == "main":
                            calibration_id, rectified_K = self._save_calibrated_main_jpeg(request, output, snapshot)
                            jpeg_geometry = self._main_geometry
                        else:
                            raise RuntimeError("requested camera JPEG stream is not calibrated")
                        with self._frame_condition:
                            self._photo_last_metadata = CameraJpegMetadata(
                                source_sequence=snapshot.sequence,
                                sensor_timestamp_ns=snapshot.sensor_timestamp_ns,
                                measurement_monotonic_ns=snapshot.measurement_monotonic_ns,
                                completed_monotonic_ns=self._checked_clock(),
                                calibration_id=calibration_id,
                                stream=stream_name,
                                width=jpeg_geometry.width,
                                height=jpeg_geometry.height,
                                rectified_K=rectified_K,
                                owner_generation=self._owner_generation,
                            )
                            self._photo_saved_count += 1
                            self._photo_last_output = output
                            self._photo_last_error = None
                            self._frame_condition.notify_all()
                    except Exception as photo_exc:
                        # Photo evidence must never terminate camera acquisition.
                        with self._frame_condition:
                            self._photo_last_error = (
                                f"{type(photo_exc).__name__}:{photo_exc}"
                            )
                            self._frame_condition.notify_all()
                    finally:
                        with self._frame_condition:
                            discard = self._discard_active_photo
                            self._active_photo = None
                            self._discard_active_photo = False
                        if discard:
                            Path(output).unlink(missing_ok=True)
            except _FrameCompletionLagExceeded as exc:
                # CPU scheduling/processing jitter can age out one request
                # without breaking the device. Keep the owner and pending
                # photo demand, but publish neither its pixels nor a sequence.
                # The finally block still releases the native request.
                with self._frame_condition:
                    self._stale_frame_drop_count += 1
                    self._last_stale_frame_lag_ns = exc.lag_ns
                    self._frame_condition.notify_all()
            except Exception as exc:
                if self._stop_event.is_set():
                    return
                with self._frame_condition:
                    self._last_error = f"{type(exc).__name__}:{exc}"
                    self._running = False
                    self._frame_condition.notify_all()
                return
            finally:
                if request is not None:
                    try:
                        request.release()
                    except Exception:
                        pass

    def _save_calibrated_main_jpeg(
        self,
        request: Picamera2Request,
        output: str,
        snapshot: CameraFrameSnapshot,
    ) -> tuple[str, tuple[tuple[float, float, float], ...]]:
        with self._lock:
            geometry = self._main_geometry
            rectifier = self._rectifier
            geometry_status = self._camera_geometry_status
        if geometry is None or rectifier is None:
            raise RuntimeError("calibrated main JPEG pipeline is unavailable")
        if geometry.pixel_format != "YUV420":
            raise RuntimeError("calibrated main JPEG currently requires YUV420")
        if not hasattr(request, "stream_map") or not hasattr(request, "picam2"):
            raise RuntimeError("calibrated main JPEG requires a native Picamera2 request")
        from picamera2 import MappedArray
        with MappedArray(request, "main", reshape=True, write=False) as mapped:
            if mapped.array is None:
                raise RuntimeError("camera main YUV420 buffer is unavailable")
            result = rectifier.rectify_yuv420_to_jpeg(
                mapped.array,
                width=geometry.width,
                height=geometry.height,
                stride_bytes=geometry.stride_bytes,
                sensor_crop=snapshot.sensor_crop,
                runtime_status=geometry_status,
                lens_position=snapshot.lens_position,
            )
        Path(output).write_bytes(result.jpeg_bytes)
        return result.calibration_id, result.rectified_K

    def _snapshot_from_request(
        self,
        request: Picamera2Request,
        geometry: CameraStreamGeometry,
    ) -> CameraFrameSnapshot:
        metadata = request.get_metadata()
        sensor_timestamp_ns = _nonnegative_int(
            metadata.get("SensorTimestamp"),
            "SensorTimestamp",
        )
        exposure_us = _nonnegative_int(metadata.get("ExposureTime", 0), "ExposureTime")
        frame_duration_us = _nonnegative_int(
            metadata.get("FrameDuration", 0),
            "FrameDuration",
        )
        measurement_monotonic_ns = self._timestamp_mapper(sensor_timestamp_ns)
        _nonnegative_int(measurement_monotonic_ns, "mapped camera measurement timestamp")
        lens_raw = metadata.get("LensPosition")
        lens_position = (
            float(lens_raw)
            if isinstance(lens_raw, (int, float)) and not isinstance(lens_raw, bool)
            else None
        )
        focus_state = str(metadata.get("AfState", "UNKNOWN")) or "UNKNOWN"
        sensor_crop = sensor_crop_from_value(metadata.get("ScalerCrop"))
        with self._lock:
            if sensor_crop is None:
                sensor_crop = self._default_sensor_crop
            rectifier = self._rectifier
            geometry_status = self._camera_geometry_status
        if rectifier is None:
            raise RuntimeError("camera calibrated-frame rectifier is unavailable")

        # Validate source order even for a request that will be dropped as old.
        # A later request must never regress behind an observed sensor time.
        received_monotonic_ns = self._checked_clock()
        if measurement_monotonic_ns > received_monotonic_ns:
            raise ValueError("mapped camera timestamp is in the future")
        with self._lock:
            previous_sensor_ns = self._last_sensor_timestamp_ns
            if previous_sensor_ns is not None and sensor_timestamp_ns <= previous_sensor_ns:
                raise RuntimeError("camera SensorTimestamp did not increase")
            self._last_sensor_timestamp_ns = sensor_timestamp_ns
        self._check_completion_lag(measurement_monotonic_ns, received_monotonic_ns)

        if hasattr(request, "stream_map") and hasattr(request, "picam2"):
            from picamera2 import MappedArray

            with MappedArray(
                request,
                geometry.stream_name,
                reshape=False,
                write=True,
            ) as mapped:
                if mapped.array is None:
                    raise RuntimeError("camera mapped buffer is unavailable")
                raw_bytes = bytes(mapped.array)
                rectified = rectifier.rectify_packed(
                    raw_bytes,
                    width=geometry.width,
                    height=geometry.height,
                    pixel_format=geometry.pixel_format,
                    stride_bytes=geometry.stride_bytes,
                    frame_size_bytes=geometry.frame_size_bytes,
                    sensor_crop=sensor_crop,
                    runtime_status=geometry_status,
                    lens_position=lens_position,
                )
                flat = mapped.array.reshape(-1)
                calibrated = np.frombuffer(rectified.image_bytes, dtype=np.uint8)
                if flat.size != calibrated.size:
                    raise RuntimeError("calibrated frame no longer matches Picamera2 buffer size")
                flat[:] = calibrated
                image_bytes = rectified.image_bytes
        else:
            # Off-target/unit-test fallback. Raw bytes remain local to this call;
            # only the rectified result is allowed into CameraFrameSnapshot.
            raw_buffer = request.make_buffer(geometry.stream_name)
            rectified = rectifier.rectify_packed(
                bytes(raw_buffer),
                width=geometry.width,
                height=geometry.height,
                pixel_format=geometry.pixel_format,
                stride_bytes=geometry.stride_bytes,
                frame_size_bytes=geometry.frame_size_bytes,
                sensor_crop=sensor_crop,
                runtime_status=geometry_status,
                lens_position=lens_position,
            )
            image_bytes = rectified.image_bytes

        completed_monotonic_ns = self._checked_clock()
        self._check_completion_lag(measurement_monotonic_ns, completed_monotonic_ns)
        with self._lock:
            self._sequence += 1
            sequence = self._sequence

        return CameraFrameSnapshot(
            sequence=sequence,
            sensor_timestamp_ns=sensor_timestamp_ns,
            measurement_monotonic_ns=measurement_monotonic_ns,
            completed_monotonic_ns=completed_monotonic_ns,
            exposure_time_ns=exposure_us * 1_000,
            frame_duration_ns=frame_duration_us * 1_000,
            width=geometry.width,
            height=geometry.height,
            pixel_format=geometry.pixel_format,
            stride_bytes=geometry.stride_bytes,
            frame_size_bytes=geometry.frame_size_bytes,
            focus_state=focus_state,
            lens_position=lens_position,
            image_bytes=image_bytes,
            calibration_state="CALIBRATED",
            calibration_id=rectified.calibration_id,
            rectified_K=rectified.rectified_K,
            rectification_duration_ns=rectified.rectification_duration_ns,
            sensor_crop=sensor_crop,
            owner_generation=self._owner_generation,
        )

    def _check_completion_lag(self, measurement_ns: int, completed_ns: int) -> None:
        if measurement_ns > completed_ns:
            raise ValueError("mapped camera timestamp is in the future")
        lag_ns = completed_ns - measurement_ns
        if lag_ns > self._config.max_frame_completion_lag_ns:
            raise _FrameCompletionLagExceeded(lag_ns)

    def _checked_clock(self) -> int:
        return _nonnegative_int(self._monotonic_ns(), "monotonic_ns")


def _camera_model(camera: Picamera2Device) -> str:
    properties = getattr(camera, "camera_properties", None)
    if not isinstance(properties, Mapping):
        raise RuntimeError("Picamera2 camera_properties are unavailable")
    return _nonempty_string(properties.get("Model"), "camera_properties.Model")


def camera_stream_geometry(
    camera: Picamera2Device,
    stream_name: str,
) -> CameraStreamGeometry:
    """Read the post-configure Picamera2 buffer contract for one stream."""
    _nonempty_string(stream_name, "stream_name")
    getter = getattr(camera, "stream_configuration", None)
    if not callable(getter):
        raise RuntimeError("Picamera2 stream_configuration is unavailable")
    value = getter(stream_name)
    if not isinstance(value, Mapping):
        raise RuntimeError("Picamera2 stream configuration must be a mapping")
    size = value.get("size")
    if not isinstance(size, (tuple, list)) or len(size) != 2:
        raise RuntimeError("Picamera2 stream size is unavailable")
    return CameraStreamGeometry(
        stream_name=stream_name,
        width=_positive_int(size[0], "stream width"),
        height=_positive_int(size[1], "stream height"),
        pixel_format=_nonempty_string(value.get("format"), "stream format"),
        stride_bytes=_positive_int(value.get("stride"), "stream stride"),
        frame_size_bytes=_positive_int(value.get("framesize"), "stream framesize"),
    )


def build_video_configuration(
    camera: Picamera2Device,
    config: Picamera2CameraConfig,
) -> object:
    """Build the single R2B4 two-stream configuration authority."""

    return camera.create_video_configuration(
        main={
            "size": (config.main_width, config.main_height),
            "format": config.main_pixel_format,
        },
        lores={
            "size": (config.width, config.height),
            "format": config.pixel_format,
        },
        controls={"FrameRate": config.fps},
        buffer_count=config.buffer_count,
        queue=config.queue,
    )


def default_camera_controls(config: Picamera2CameraConfig) -> Mapping[str, object]:
    """Return Camera Module 3 focus controls closed to the calibration contract."""

    if not config.continuous_autofocus and config.fixed_lens_position is None:
        return {}
    try:
        from libcamera import controls  # type: ignore[import-not-found]
    except ImportError as exc:  # pragma: no cover - hardware/deployment path
        raise RuntimeError("libcamera Python controls are unavailable") from exc
    if config.fixed_lens_position is not None:
        return {
            "AfMode": controls.AfModeEnum.Manual,
            "LensPosition": config.fixed_lens_position,
        }
    return {
        "AfMode": controls.AfModeEnum.Continuous,
        "AfSpeed": controls.AfSpeedEnum.Normal,
    }


def raspberry_pi_sensor_timestamp_to_monotonic_ns(sensor_timestamp_ns: int) -> int:
    """Map Picamera2 SensorTimestamp to the R2B4 monotonic domain.

    Raspberry Pi documents SensorTimestamp as nanoseconds since system boot,
    sampled when the first pixel is read out.  Picamera2 itself uses
    ``time.monotonic_ns()`` for flush-time comparisons, so the supported Pi
    camera stack exposes this timestamp in the same monotonic boot-time domain.
    The mapping is therefore intentionally identity, with runtime future/lag
    validation performed for every frame.
    """

    return _nonnegative_int(sensor_timestamp_ns, "sensor_timestamp_ns")


def default_picamera2_factory(camera_index: int) -> Picamera2Device:
    """Open Picamera2 lazily; deployment owns python3-picamera2 installation."""

    try:
        from picamera2 import Picamera2  # type: ignore[import-not-found]
    except ImportError as exc:  # pragma: no cover - hardware/deployment path
        raise RuntimeError(
            "Picamera2 is unavailable; install the Raspberry Pi system package "
            "python3-picamera2"
        ) from exc
    return Picamera2(camera_num=camera_index)


__all__ = [
    "CameraControlsFactory",
    "CameraEdgeSnapshot",
    "CameraFramePort",
    "CameraFrameSnapshot",
    "CameraPhotoStatus",
    "CameraRuntimeStatus",
    "CameraStreamGeometry",
    "NativePicamera2Camera",
    "Picamera2CameraConfig",
    "Picamera2Device",
    "Picamera2Factory",
    "Picamera2Request",
    "SensorTimestampMapper",
    "build_video_configuration",
    "camera_stream_geometry",
    "default_camera_controls",
    "default_picamera2_factory",
    "picamera2_camera_config_from_mapping",
    "raspberry_pi_sensor_timestamp_to_monotonic_ns",
]
