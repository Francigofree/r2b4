"""Native V3 live IMU heading source with an injected fused-reading backend."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Protocol

from r2b4_orchestration.capability import SensorIntegritySnapshot, SensorUnavailable, TransportSemantics, latest_state_snapshot

from r2b4_motion.contracts import (
    DataField,
    DeviceHealth,
    DeviceHealthState,
    DeviceSample,
    TickContext,
)

from .live_inputs import LiveDeviceSnapshot


def _finite(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(f"{name} must be finite numeric")
    return float(value)


def _nonnegative_integer(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


def _calibration_level(value: object, name: str) -> int:
    level = _nonnegative_integer(value, name)
    if level > 3:
        raise ValueError(f"{name} must be within [0, 3]")
    return level


@dataclass(frozen=True, slots=True)
class NativeImuConfig:
    """Immutable identity and admission thresholds for one fused IMU source."""

    device_id: str
    minimum_confidence: float
    minimum_calibration: int
    allow_rate_only: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.device_id, str) or not self.device_id.strip():
            raise ValueError("device_id must be a non-empty string")
        confidence = _finite(self.minimum_confidence, "minimum_confidence")
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("minimum_confidence must be within [0, 1]")
        _calibration_level(self.minimum_calibration, "minimum_calibration")
        if type(self.allow_rate_only) is not bool:
            raise ValueError("allow_rate_only must be bool")


@dataclass(frozen=True, slots=True)
class ImuHeadingReading:
    """One backend-owned heading observation in the canonical V3 pose frame.

    ``yaw_rad`` and ``omega_rad_s`` are radians with positive values turning
    counter-clockwise/left.  A concrete backend is responsible for any sensor
    axis, sign or degree conversion before constructing this value.
    """

    sequence: int
    captured_monotonic_ns: int
    yaw_rad: float
    omega_rad_s: float
    confidence: float
    calibration: int
    stale: bool
    timing_valid: bool
    omega_confidence: float | None = None
    omega_calibration: int | None = None
    read_started_monotonic_ns: int | None = None
    read_completed_monotonic_ns: int | None = None
    # None is a historical producer without physical-time evidence. False is
    # explicit unqualified time and must never fall back to tick coincidence.
    sample_time_qualified: bool | None = None
    sample_time_latest_ns: int | None = None

    def __post_init__(self) -> None:
        _nonnegative_integer(self.sequence, "sequence")
        _nonnegative_integer(self.captured_monotonic_ns, "captured_monotonic_ns")
        yaw = _finite(self.yaw_rad, "yaw_rad")
        if not -math.pi <= yaw <= math.pi:
            raise ValueError("yaw_rad must be within [-pi, pi]")
        _finite(self.omega_rad_s, "omega_rad_s")
        confidence = _finite(self.confidence, "confidence")
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("confidence must be within [0, 1]")
        _calibration_level(self.calibration, "calibration")
        if type(self.stale) is not bool:
            raise ValueError("stale must be bool")
        if type(self.timing_valid) is not bool:
            raise ValueError("timing_valid must be bool")
        if self.omega_confidence is not None:
            omega_confidence = _finite(
                self.omega_confidence,
                "omega_confidence",
            )
            if not 0.0 <= omega_confidence <= 1.0:
                raise ValueError("omega_confidence must be within [0, 1]")
        if self.omega_calibration is not None:
            _calibration_level(self.omega_calibration, "omega_calibration")
        if self.sample_time_qualified is not None and type(self.sample_time_qualified) is not bool:
            raise ValueError("sample_time_qualified must be bool or None")
        start, end = self.read_started_monotonic_ns, self.read_completed_monotonic_ns
        if self.sample_time_qualified is None and (start is not None or end is not None):
            raise ValueError("IMU read bounds require explicit physical-time qualification")
        if (start is None) != (end is None):
            raise ValueError("IMU read bounds must be a complete pair")
        if start is not None:
            _nonnegative_integer(start, "read_started_monotonic_ns")
            _nonnegative_integer(end, "read_completed_monotonic_ns")
            if end < start:
                raise ValueError("IMU read bounds are reversed")
        if self.sample_time_qualified is True:
            latest = _nonnegative_integer(self.sample_time_latest_ns, "sample_time_latest_ns")
            if start is None or not self.captured_monotonic_ns <= start <= latest == end:
                raise ValueError("qualified IMU sample must retain conservative burst bounds")
        elif self.sample_time_latest_ns is not None:
            raise ValueError("unqualified IMU time cannot have a physical upper bound")

    @property
    def resolved_omega_confidence(self) -> float:
        return (
            self.confidence
            if self.omega_confidence is None
            else self.omega_confidence
        )

    @property
    def resolved_omega_calibration(self) -> int:
        return (
            self.calibration
            if self.omega_calibration is None
            else self.omega_calibration
        )


class ImuHeadingBackend(Protocol):
    """Injected edge backend; implementations remain outside V3 layers."""

    def read(self, context: TickContext) -> ImuHeadingReading: ...


class NativeImuSource:
    """Convert one injected fused IMU reading into one native device snapshot."""

    transport_semantics = TransportSemantics.LATEST_STATE

    __slots__ = ("_backend", "_config", "_latest", "_error", "_read_errors")

    def __init__(self, backend: ImuHeadingBackend, config: NativeImuConfig) -> None:
        if not isinstance(config, NativeImuConfig):
            raise TypeError("config must be NativeImuConfig")
        self._backend = backend
        self._config = config
        self._latest = None
        self._error = None
        self._read_errors = 0

    def capability_snapshot(self, observed_monotonic_ns: int, *, stale_after_ns: int = 250_000_000):
        reading = self._latest
        rate_only = self._config.allow_rate_only
        return latest_state_snapshot(
            name="imu.heading_rate", observed_monotonic_ns=observed_monotonic_ns,
            source_sequence=None if reading is None else reading.sequence,
            source_monotonic_ns=None if reading is None else reading.captured_monotonic_ns,
            stale_after_ns=stale_after_ns, running=True, error=self._error,
            stale=False if reading is None else reading.stale,
            timing_valid=True if reading is None else reading.timing_valid,
            degraded=reading is not None and (
                (reading.resolved_omega_confidence if rate_only else reading.confidence) < self._config.minimum_confidence
                or (reading.resolved_omega_calibration if rate_only else reading.calibration) < self._config.minimum_calibration
            ),
        )

    def integrity_snapshot(self) -> SensorIntegritySnapshot | None:
        reading = self._latest
        if reading is None:
            return None
        rate_only = self._config.allow_rate_only
        return SensorIntegritySnapshot(
            source_sequence=reading.sequence,
            source_monotonic_ns=reading.captured_monotonic_ns,
            timing_valid=reading.timing_valid,
            measurement_valid=reading.timing_valid and not reading.stale
                and (reading.resolved_omega_confidence if rate_only else reading.confidence) >= self._config.minimum_confidence
                and (reading.resolved_omega_calibration if rate_only else reading.calibration) >= self._config.minimum_calibration,
            read_errors=self._read_errors,
        )

    @property
    def device_id(self) -> str:
        return self._config.device_id

    def read(self, context: TickContext) -> LiveDeviceSnapshot:
        if not isinstance(context, TickContext):
            raise TypeError("context must be TickContext")
        try:
            reading = self._backend.read(context)
        except SensorUnavailable:
            self._latest = None
            self._error = None
            return LiveDeviceSnapshot(
                context, DeviceHealth(self.device_id, DeviceHealthState.DEGRADED,
                                      "IMU_RESTARTING"),
            )
        except Exception as exc:
            self._read_errors += 1
            self._error = f"{type(exc).__name__}:{exc}"[:256]
            return LiveDeviceSnapshot(
                context,
                DeviceHealth(self.device_id, DeviceHealthState.FAILED,
                             "IMU_READ_ERROR:" + re.sub(r"[^A-Za-z0-9_.:/-]+", "_", self._error[:240])),
            )
        if not isinstance(reading, ImuHeadingReading):
            raise TypeError("IMU backend must return ImuHeadingReading")
        self._latest = reading
        self._error = None

        if not reading.timing_valid:
            health = DeviceHealth(
                self.device_id,
                DeviceHealthState.FAILED,
                "IMU_TIMING_INVALID",
            )
        elif reading.stale:
            health = DeviceHealth(
                self.device_id,
                DeviceHealthState.DEGRADED,
                "IMU_STALE",
            )
        elif (
            self._config.allow_rate_only
            and reading.resolved_omega_calibration
            < self._config.minimum_calibration
        ):
            health = DeviceHealth(
                self.device_id,
                DeviceHealthState.DEGRADED,
                "IMU_RATE_CALIBRATION_LOW",
            )
        elif (
            self._config.allow_rate_only
            and reading.resolved_omega_confidence
            < self._config.minimum_confidence
        ):
            health = DeviceHealth(
                self.device_id,
                DeviceHealthState.DEGRADED,
                "IMU_RATE_CONFIDENCE_LOW",
            )
        elif (
            not self._config.allow_rate_only
            and reading.calibration < self._config.minimum_calibration
        ):
            health = DeviceHealth(
                self.device_id,
                DeviceHealthState.DEGRADED,
                "IMU_CALIBRATION_LOW",
            )
        elif (
            not self._config.allow_rate_only
            and reading.confidence < self._config.minimum_confidence
        ):
            health = DeviceHealth(
                self.device_id,
                DeviceHealthState.DEGRADED,
                "IMU_LOW_CONFIDENCE",
            )
        else:
            health = DeviceHealth(self.device_id, DeviceHealthState.OK)

        sample = DeviceSample(
            device_id=self.device_id,
            kind="ekf_heading",
            sequence=reading.sequence,
            captured_monotonic_ns=reading.captured_monotonic_ns,
            values=(
                DataField("measurement_stale", reading.stale),
                DataField("measurement_timing_valid", reading.timing_valid),
                DataField("yaw_rad", reading.yaw_rad),
                DataField("omega_rad_s", reading.omega_rad_s),
                DataField("confidence", reading.confidence),
                DataField("calibration", reading.calibration),
                DataField(
                    "omega_confidence",
                    reading.resolved_omega_confidence,
                ),
                DataField(
                    "omega_calibration",
                    reading.resolved_omega_calibration,
                ),
            ) + (() if reading.sample_time_qualified is None else (
                DataField("sample_time_qualified", reading.sample_time_qualified),
                DataField("sample_time_latest_ns", reading.sample_time_latest_ns),
                DataField("read_started_monotonic_ns", reading.read_started_monotonic_ns),
                DataField("read_completed_monotonic_ns", reading.read_completed_monotonic_ns),
            )),
        )
        return LiveDeviceSnapshot(context, health, (sample,))


__all__ = [
    "ImuHeadingBackend",
    "ImuHeadingReading",
    "NativeImuConfig",
    "NativeImuSource",
]
