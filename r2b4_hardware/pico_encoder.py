"""Cached Pico encoder edge; no device access or host velocity estimation."""
from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Callable

from r2b4_orchestration.capability import SensorIntegritySnapshot, latest_state_snapshot
from r2b4_motion.contracts import (DataField, DeviceHealth, DeviceHealthState, DeviceSample,
                          McuWheelMeasurement, TickContext)
from r2b4_motion.contracts.base import require_nonnegative, require_token
from r2b4_motion.wheel_motion import validate_velocity_quality_band, velocity_quality
from .live_encoder import NativeEncoderSource
from .live_inputs import LiveDeviceSnapshot
from .pico_drive import HEALTHY, LEFT_VELOCITY, RIGHT_VELOCITY, ProtocolFault
from .pico_drive_control import ControlObservation, PicoControlSession


@dataclass(frozen=True, slots=True)
class PicoEncoderConfig:
    device_id: str
    board_id: bytes
    encoder_config_sha256: bytes
    boot_id: int
    session_id: int
    config_revision: int
    config_crc32: int
    config_length: int
    left_step_pm: int
    right_step_pm: int
    maximum_abs_velocity_mps: float
    minimum_reliable_speed_mps: float = .15
    velocity_unreliable_below_mps: float = .13
    maximum_age_ns: int = 100_000_000
    maximum_uncertainty_ns: int = 2_000_000

    def __post_init__(self):
        require_token(self.device_id, 'device_id')
        if type(self.board_id) is not bytes or len(self.board_id) != 8 or not any(self.board_id):
            raise ValueError('board_id must contain the explicit eight-byte identity')
        if type(self.encoder_config_sha256) is not bytes or len(self.encoder_config_sha256) != 32:
            raise ValueError('encoder configuration SHA256 required')
        for name in ('boot_id', 'session_id', 'config_revision', 'left_step_pm', 'right_step_pm',
                     'maximum_age_ns', 'maximum_uncertainty_ns'):
            require_nonnegative(getattr(self, name), name)
            if not getattr(self, name):
                raise ValueError(f'{name} must be positive')
        require_nonnegative(self.config_crc32, 'config_crc32')
        if not 124 <= self.config_length <= 2200:
            raise ValueError('invalid CONFIG length')
        if (isinstance(self.maximum_abs_velocity_mps, bool)
                or not math.isfinite(self.maximum_abs_velocity_mps)
                or self.maximum_abs_velocity_mps <= 0):
            raise ValueError('physical velocity bound must be positive')
        validate_velocity_quality_band(self.velocity_unreliable_below_mps, self.minimum_reliable_speed_mps)

    @classmethod
    def from_session(cls, device_id: str, session: PicoControlSession, **kwargs):
        """Pin the acknowledged endpoint; later identity changes never rebind it."""
        hello, config = session.hello, session.config
        if hello is None or config is None or not session.config_confirmed:
            raise ProtocolFault('Pico encoder requires acknowledged HELLO and CONFIG')
        return cls(device_id, hello.board_id, hello.config_sha256, hello.boot_id,
                   hello.session_id, config.revision, config.crc32, len(config.data),
                   hello.left_step_pm, hello.right_step_pm,
                   struct.unpack_from('<d', config.data, 88)[0], **kwargs)


class PicoEncoderSource(NativeEncoderSource):
    """Read an owner's immutable cache; never call a transport or estimate speed."""
    def __init__(self, config: PicoEncoderConfig,
                 latest: Callable[[int], ControlObservation | None]):
        if not isinstance(config, PicoEncoderConfig) or not callable(latest):
            raise TypeError('Pico encoder requires typed config and cached latest callback')
        self._config, self._read_latest = config, latest
        self._latest = None
        self._closed = False
        self._error = None
        self._previous = None
        self._previous_observation = None
        self._generation = 0

    @property
    def device_id(self):
        return self._config.device_id

    def close(self):
        self._closed = True
        self._latest = None

    def capability_snapshot(self, observed_monotonic_ns, *, stale_after_ns=100_000_000):
        m = self._latest
        return latest_state_snapshot(name='encoder.velocity', observed_monotonic_ns=observed_monotonic_ns,
            source_sequence=None if m is None else m.acquisition_sequence,
            source_monotonic_ns=None if m is None else m.earliest_capture_ns,
            stale_after_ns=min(stale_after_ns, self._config.maximum_age_ns),
            running=not self._closed, error=self._error)

    def integrity_snapshot(self):
        m = self._latest
        if m is None:
            return None
        return SensorIntegritySnapshot(m.acquisition_sequence, m.earliest_capture_ns,
            True, self._error is None, measurement_rejection=self._error)

    def read(self, context: TickContext):
        if not isinstance(context, TickContext):
            raise TypeError('context must be TickContext')
        if self._closed:
            raise RuntimeError('Pico encoder source closed')
        if self._error is not None:
            raise ProtocolFault(self._error)
        o = self._read_latest(context.monotonic_ns)
        if o is None:
            self._latest = None
            return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                DeviceHealthState.DEGRADED, 'PICO_FEEDBACK_UNAVAILABLE'))
        if not isinstance(o, ControlObservation):
            raise TypeError('Pico cached feedback must be ControlObservation')
        f, c = o.feedback, self._config
        if ((f.boot_id, f.session_id) != (c.boot_id, c.session_id)
                or (f.config_revision, f.config_crc32, f.config_length)
                != (c.config_revision, c.config_crc32, c.config_length)):
            self._error = 'PICO_IDENTITY_CHANGED'
            raise ProtocolFault(self._error)
        if not f.measurement_metadata:
            self._latest = None
            return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                DeviceHealthState.DEGRADED, 'PICO_BASELINE_UNAVAILABLE'))
        now = context.monotonic_ns
        if (not f.flags & HEALTHY or not 0 <= o.earliest_capture_ns <= o.latest_capture_ns <= o.receipt_ns
                or now-o.earliest_capture_ns > c.maximum_age_ns
                or o.latest_capture_ns-o.earliest_capture_ns > c.maximum_uncertainty_ns):
            self._latest = None
            return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                DeviceHealthState.DEGRADED, 'PICO_MEASUREMENT_INVALID'))
        if max(abs(f.left_speed_um_s), abs(f.right_speed_um_s))/1e6 > c.maximum_abs_velocity_mps:
            self._error = 'PICO_ENCODER_OVERSPEED'
            raise ProtocolFault(self._error)
        previous = self._previous
        if previous is not None:
            if (f.sequence < previous.acquisition_sequence or f.arm_epoch < previous.arm_epoch
                    or o.mapping_revision < previous.mapping_revision):
                self._error = 'PICO_MEASUREMENT_REGRESSION'
                raise ProtocolFault(self._error)
            if f.sequence == previous.acquisition_sequence:
                # A cached sample retains exactly its old authority and timestamp.
                if o != self._previous_observation:
                    self._error = 'PICO_DUPLICATE_MEASUREMENT_CHANGED'
                    raise ProtocolFault(self._error)
                if self._latest is not previous:
                    # A published loss already revoked this cached evidence.
                    # Only a genuinely new acquisition can restore readiness.
                    return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                        DeviceHealthState.DEGRADED, 'PICO_MEASUREMENT_NOT_NEW'))
                self._latest = previous
                return LiveDeviceSnapshot(context, DeviceHealth(self.device_id, DeviceHealthState.OK),
                    (self._sample(previous),))
            if f.capture_us <= previous.capture_us or o.earliest_capture_ns <= previous.earliest_capture_ns:
                self._error = 'PICO_MEASUREMENT_REGRESSION'
                raise ProtocolFault(self._error)
            # STOP/CLEAR change permission epochs, never the boot-local count
            # reference. Resetting odometry here would discard valid motion.
        m = McuWheelMeasurement(c.board_id.hex(), c.encoder_config_sha256.hex(),
            f.boot_id, f.session_id, f.arm_epoch, f.config_revision, f.config_crc32,
            f.sequence, f.capture_us, o.receipt_ns, o.earliest_capture_ns, o.latest_capture_ns,
            o.mapping_revision, f.left_count, f.right_count, c.left_step_pm, c.right_step_pm,
            f.left_edge_us, f.right_edge_us, f.left_speed_um_s, f.right_speed_um_s,
            f.left_window_start_us, f.left_window_end_us, f.right_window_start_us, f.right_window_end_us,
            f.left_uncertainty_um_s, f.right_uncertainty_um_s,
            bool(f.flags & LEFT_VELOCITY), bool(f.flags & RIGHT_VELOCITY), f.applied_sequence,
            f.left_output_ppm, f.right_output_ppm, f.output_applied_us, f.state, f.fault,
            o.config_confirmed, o.post_commit_baseline,
            o.left_window_host_ns, o.right_window_host_ns)
        if o.receipt_ns > now:
            # The USB owner can publish between the tick stamp and this cache
            # read. Close only evidence already known at the tick boundary;
            # preserve the old acquisition rather than inventing a loss/reset.
            # Validate the new sample first, and never hide a revoked epoch,
            # new fault or lost CONFIG/baseline behind the earlier authority.
            if (previous is not None and self._latest is previous
                    and 0 <= now-previous.earliest_capture_ns <= c.maximum_age_ns
                    and previous.receipt_ns <= now
                    and m.arm_epoch == previous.arm_epoch
                    and (not m.fault or m.fault == previous.fault)
                    and (m.config_confirmed or not previous.config_confirmed)
                    and (m.post_commit_baseline or not previous.post_commit_baseline)
                    and not (m.state == 0 and previous.state in (1, 2))):
                self._latest = previous
                return LiveDeviceSnapshot(context, DeviceHealth(self.device_id, DeviceHealthState.OK),
                    (self._sample(previous),))
            self._latest = None
            return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                DeviceHealthState.DEGRADED, 'PICO_FEEDBACK_PENDING'))
        self._latest = self._previous = m
        self._previous_observation = o
        self._error = None
        return LiveDeviceSnapshot(context, DeviceHealth(self.device_id, DeviceHealthState.OK), (self._sample(m),))

    def _sample(self, m):
        c = self._config
        left, right = m.left_speed_um_s/1e6, m.right_speed_um_s/1e6
        qualified = m.left_velocity_valid and m.right_velocity_valid
        values = dict(counter_generation=self._generation, left_mps=left, right_mps=right,
            trust=1. if qualified else 0., measurement_stale=False, measurement_timing_valid=True,
            rejection_code='NONE' if qualified else 'BASELINE',
            left_counter_running=True, right_counter_running=True,
            raw_left_pulse_count=m.left_count, raw_right_pulse_count=m.right_count,
            raw_left_distance_m=m.left_count*m.left_step_pm/1e12,
            raw_right_distance_m=m.right_count*m.right_step_pm/1e12,
            left_velocity_quality=velocity_quality(left, c.minimum_reliable_speed_mps, c.velocity_unreliable_below_mps),
            right_velocity_quality=velocity_quality(right, c.minimum_reliable_speed_mps, c.velocity_unreliable_below_mps))
        return DeviceSample(self.device_id, 'wheel_velocity', m.acquisition_sequence,
            m.earliest_capture_ns, tuple(DataField(k, v) for k, v in values.items()), m)
