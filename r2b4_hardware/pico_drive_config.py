"""Canonical drive settings and bounded CONFIG transaction; no device I/O.

CONTROL_MODEL is deliberately distinct from a motor-enabled endpoint. This
module is not a production actuator adapter or an alternate command ingress.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
import struct
import zlib

from r2b4_hardware.pico_drive import Frame, Kind, ProtocolFault, _u64
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from r2b4_orchestration.config import ResolvedRobotConfig
from r2b4_motion.actuator import WHEEL_CURVE_NAMES

MAX_BLOB = 2200
_ACK = struct.Struct('<QQQIIIIIIQBBBB')


@dataclass(frozen=True, slots=True)
class PicoTiming:
    """MCU timing policy; software defaults do not establish physical bounds."""
    maximum_lease_us: int = 100_000
    maximum_sample_gap_us: int = 3_000
    missing_edge_us: int = 150_000
    servo_period_us: int = 1_000
    reversal_hold_us: int = 2_000

    def __post_init__(self):
        values = (self.maximum_lease_us, self.maximum_sample_gap_us,
                  self.missing_edge_us, self.servo_period_us, self.reversal_hold_us)
        if any(type(value) is not int or not 0 <= value <= 0xffffffff for value in values):
            raise ValueError('timing must use uint32 microseconds')
        if not (1_000 <= self.servo_period_us <= self.maximum_sample_gap_us <= 100_000
                and self.maximum_sample_gap_us <= self.maximum_lease_us <= 1_000_000
                and self.maximum_sample_gap_us <= self.missing_edge_us <= 1_000_000
                and self.reversal_hold_us <= self.maximum_lease_us):
            raise ValueError('inconsistent Pico timing policy')


@dataclass(frozen=True, slots=True)
class DriveConfigBlob:
    revision: int
    data: bytes

    def __post_init__(self):
        if (type(self.revision) is not int or not 1 <= self.revision <= 0xffffffff
                or type(self.data) is not bytes or not 124 <= len(self.data) <= MAX_BLOB
                or self.data[:4] != b'DRC1'
                or struct.unpack_from('<I', self.data, 4)[0] != self.revision):
            raise ValueError('invalid bounded DRC1 config blob')

    @property
    def crc32(self) -> int:
        return zlib.crc32(self.data)

    @property
    def sha256(self) -> str:
        """Host artifact provenance; MCU ACK verifies CRC32, not SHA256."""
        return hashlib.sha256(self.data).hexdigest()


def drive_config(resolved: ResolvedRobotConfig, *, revision: int,
                 timing: PicoTiming) -> DriveConfigBlob:
    """Resolve all four curves and physical settings from the existing snapshot."""
    return runtime_drive_config(resolved.runtime,revision=revision,timing=timing)


def runtime_drive_config(runtime, *, revision: int, timing: PicoTiming) -> DriveConfigBlob:
    """Same closed runtime snapshot used at physical provider construction."""
    if type(revision) is not int or not 1 <= revision <= 0xffffffff:
        raise ValueError('revision must be positive uint32')
    if not isinstance(timing, PicoTiming):
        raise TypeError('explicit PicoTiming required')
    composition = runtime.composition
    control, motor = composition.live_control.control, composition.motor_output
    inputs = runtime.sensor_inputs.inputs
    channels = (inputs.encoder_counter.left, inputs.encoder_counter.right)
    encoder, pi = inputs.encoder_backend, control.wheel_pi
    if motor.left.pwm_decay_mode.value != 'brake' or motor.right.pwm_decay_mode.value != 'brake':
        raise ValueError('DRC1 supports brake mode only')
    if not 1000 <= motor.pwm_frequency_hz <= 50_000:
        raise ValueError('unsupported PWM frequency')
    flags = (1 | (int(channels[0].pull_up) << 1) | (int(channels[1].pull_up) << 2)
             | (int(motor.left.invert) << 3) | (int(motor.right.invert) << 4))
    limits = control.operational_constraints.wheel_limits
    scalars = (control.chassis_control.track_width_m, encoder.left_step_distance_m,
               encoder.right_step_distance_m, pi.kp, pi.ki, pi.integrator_limit,
               pi.max_normalized_output, limits.maximum_mps, limits.minimum_mps,
               encoder.maximum_abs_velocity_mps)
    if any(not math.isfinite(x) for x in scalars) or scalars[-1] > 100:
        raise ValueError('nonfinite settings or unsupported observed speed')
    blob = bytearray(struct.pack('<4sIII10d2i5I', b'DRC1', revision, flags,
        motor.pwm_frequency_hz, *scalars,
        *((1 if ch.forward_b_level else -1) * (-1 if ch.invert else 1) for ch in channels),
        timing.maximum_lease_us, timing.maximum_sample_gap_us, timing.missing_edge_us,
        timing.servo_period_us, timing.reversal_hold_us))
    curves = {curve.name: curve for curve in control.speed_map.curves}
    for name in WHEEL_CURVE_NAMES:
        curve = curves[name]
        # Preserve the canonical sub-first-knot interpolation, including its
        # maintenance floor. Zero target is still an explicit LOW/LOW path in
        # the controller; this anchor is used only for positive speed magnitude.
        floor = min(curve.maintenance_output, curve.points[0].normalized_output)
        points = ((0., floor),) if floor else ()
        points += tuple((point.speed_mps, point.normalized_output) for point in curve.points)
        if not 2 <= len(points) <= 32:
            raise ValueError('Pico curve capacity exceeded (32 points including maintenance anchor)')
        blob.extend(struct.pack('<I', len(points)))
        for speed, output in points:
            if output > pi.max_normalized_output:
                raise ValueError('calibrated curve exceeds output limit')
            blob.extend(struct.pack('<dd', speed, output))
    return DriveConfigBlob(revision, bytes(blob))


@dataclass(frozen=True, slots=True)
class AppliedConfig:
    boot_id: int
    session_id: int
    arm_epoch: int
    revision: int
    crc32: int
    length: int
    baseline_ready: bool


class ConfigTransfer:
    """One bounded, sequential CONFIG transaction.

    A caller sends exactly one request, validates its ACK, then asks for the
    next. There is no retry, reconnection, queue, ARM or device ownership here.
    ACK loss is terminal for this object; it cannot manufacture ARM readiness.
    """
    def __init__(self, config: DriveConfigBlob, *, boot_id: int, session_id: int,
                 arm_epoch: int, first_sequence: int):
        self.config = config
        self.boot_id = _u64(boot_id, 'boot', positive=True)
        self.session_id = _u64(session_id, 'session', positive=True)
        self.arm_epoch = _u64(arm_epoch, 'epoch', positive=True)
        self.sequence = _u64(first_sequence, 'sequence', positive=True)
        self.transfer_id = self.sequence
        self.offset = 0
        self.phase = 1
        self.pending: Frame | None = None
        self.applied: AppliedConfig | None = None
        self.fault: str | None = None

    def request(self) -> Frame:
        if self.fault or self.pending or self.applied:
            raise ProtocolFault('CONFIG unavailable, pending or complete')
        if self.sequence == (1 << 64)-1:
            self.abort('request sequence exhausted')
            raise ProtocolFault(self.fault)
        prefix = struct.pack('<QQQIQ', self.boot_id, self.session_id, self.arm_epoch,
                             self.phase, self.transfer_id)
        if self.phase == 1:
            body = struct.pack('<III', len(self.config.data), self.config.crc32, self.config.revision)
        elif self.phase == 2:
            body = struct.pack('<I', self.offset)+self.config.data[self.offset:self.offset+192]
        else:
            body = b''
        self.pending = Frame(Kind.CONFIG, self.sequence, prefix+body)
        return self.pending

    def abort(self, reason: str) -> None:
        self.fault = reason
        self.applied = None
        self.pending = None

    def accept(self, reply: Frame) -> AppliedConfig | None:
        pending = self.pending
        try:
            if (not pending or self.fault or reply.kind != Kind.ACK
                    or reply.sequence != pending.sequence or len(reply.payload) != _ACK.size):
                raise ProtocolFault('CONFIG ACK correlation')
            boot, session, epoch, result, kind, revision, crc, length, used, transfer, state, fault, ready, reserved = _ACK.unpack(reply.payload)
            if ((boot, session) != (self.boot_id, self.session_id) or result or kind != Kind.CONFIG
                    or state != 0 or fault or ready not in (0, 1) or reserved):
                raise ProtocolFault('CONFIG ACK identity, state or rejection')
            if self.phase < 3:
                expected = 0 if self.phase == 1 else self.offset+len(pending.payload)-40
                if epoch != self.arm_epoch or transfer != self.transfer_id or used != expected:
                    raise ProtocolFault('CONFIG staging ACK')
                self.offset = expected
                self.phase = 3 if self.offset == len(self.config.data) else 2
            else:
                if (epoch != self.arm_epoch+1 or transfer or used or ready
                        or (revision, crc, length) != (self.config.revision, self.config.crc32, len(self.config.data))):
                    raise ProtocolFault('CONFIG applied ACK')
                self.applied = AppliedConfig(boot, session, epoch, revision, crc, length, False)
            self.pending = None
            self.sequence += 1
            return self.applied
        except (ProtocolFault, struct.error) as error:
            self.abort(str(error))
            raise ProtocolFault(str(error)) from error
