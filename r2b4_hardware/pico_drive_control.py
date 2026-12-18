"""Shared CONFIG/control session and bounded stream owner.

The base session requires the exact motor-disabled CONTROL_MODEL capability;
the production PicoMotorSession supplies its separate motor-enabled profile.
This protocol owner is not a production command ingress.
The caller supplies original decision/deadline times; no automatic ARM, retry,
reconnect, fault clearing, device discovery or opening occurs here.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import struct
import time

from r2b4_hardware.pico_drive import (
    ClockInterval, Feedback, Frame, GRAY_MONITOR, HEALTHY, Kind,
    MappingUnavailable, NonblockingTransport, PicoProbeSession, ProtocolFault,
    WireParser, _FEEDBACK, _u64, encode_frame,
)
from r2b4_hardware.pico_drive_config import ConfigTransfer, DriveConfigBlob
from r2b4_motion.contracts import FinalActuation

_ACK = struct.Struct('<QQQIIIIIIQBBBB')
_CONFIG = struct.Struct('<III')
_MEASUREMENT = struct.Struct('<QQQQIIiiQ')


def acquisition_fault_description(detail: int) -> str:
    """Firmware-owned passive subcause; it never grants health or recovery."""
    names = ('left_counter_irq', 'right_counter_irq', 'left_gray_irq', 'right_gray_irq',
             'left_fifo_timeout', 'right_fifo_timeout', 'left_encoder_update',
             'right_encoder_update', 'unspecified_acquisition')
    return '|'.join(name for bit, name in enumerate(names) if detail & (1 << bit)) or 'unreported'


@dataclass(frozen=True, slots=True)
class ControlFeedback(Feedback):
    config_revision: int
    config_crc32: int
    config_length: int
    left_window_start_us: int = 0
    left_window_end_us: int = 0
    right_window_start_us: int = 0
    right_window_end_us: int = 0
    left_uncertainty_um_s: int = 0
    right_uncertainty_um_s: int = 0
    left_output_ppm: int = 0
    right_output_ppm: int = 0
    output_applied_us: int = 0
    measurement_metadata: bool = False
    acquisition_fault_detail: int = 0


@dataclass(frozen=True, slots=True)
class ControlObservation:
    feedback: ControlFeedback
    receipt_ns: int
    earliest_capture_ns: int
    latest_capture_ns: int
    mapping_revision: int
    config_confirmed: bool = False
    post_commit_baseline: bool = False
    # Earliest/latest start, earliest/latest end; closed with mapping_revision.
    left_window_host_ns: tuple[int, int, int, int] | None = None
    right_window_host_ns: tuple[int, int, int, int] | None = None


@dataclass(frozen=True, slots=True)
class ControlAck:
    boot_id: int
    session_id: int
    arm_epoch: int
    result: int
    request_kind: int
    revision: int
    crc32: int
    length: int
    staged_bytes: int
    transaction_id: int
    state: int
    fault: int
    baseline_ready: int
    reserved: int


@dataclass(frozen=True, slots=True)
class _Pending:
    frame: Frame
    since_ns: int
    epoch: int
    state: int | None
    expires_ns: int | None = None


class PicoControlSession(PicoProbeSession):
    """One explicit session against a motor-disabled control endpoint.

    One request is outstanding, except restrictive STOP may supersede it. An
    ACK confirms model acceptance, never physical application. Fresh feedback
    after APPLY/CLEAR is required even when an ACK reports baseline readiness.
    """
    EXPECTED_CAPABILITIES = 6  # GRAY_MONITOR | CONTROL_MODEL; MOTOR is absent.

    def __init__(self, board_id: bytes, config_sha256: bytes, *, session_id: int | None = None,
                 clock: ClockInterval | None = None):
        super().__init__(board_id, config_sha256, session_id=session_id, clock=clock)
        self.pending: _Pending | None = None
        self.transfer: ConfigTransfer | None = None
        self.config: DriveConfigBlob | None = None
        self.config_confirmed = False
        self.epoch = 0
        self.state: int | None = None
        self.device_fault = 0
        self.last_ack: ControlAck | None = None
        self._transfer_since_ns = 0
        self._baseline_after_ns = 0
        self._last_goal_sequence = 0
        self._armed_epoch = 0
        self._lease_expires_ns = 0
        self._measurement: ControlObservation | None = None

    def _fail(self, reason: str):
        self._measurement = None
        self.pending = None
        if self.transfer is not None:
            self.transfer.abort(reason)
        self.config_confirmed = False
        self.last_ack = None
        super()._fail(reason)

    def _idle(self, now_ns: int):
        self._now(now_ns)
        if self.pending or self.pending_hello or self.pending_sync:
            raise ProtocolFault('request already pending')

    def hello_request(self, now_ns: int) -> Frame:
        self._idle(now_ns)
        return super().hello_request(now_ns)

    def sync_request(self, now_ns: int) -> Frame:
        self._idle(now_ns)
        if self.transfer and not self.transfer.applied:
            raise ProtocolFault('CONFIG transaction owns request sequence')
        return super().sync_request(now_ns)

    def check_timeout(self, now_ns: int):
        self._now(now_ns)
        starts = [p[1] for p in (self.pending_hello, self.pending_sync) if p is not None]
        if self.pending:
            starts.append(self.pending.since_ns)
        if any(now_ns-start >= 500_000_000 for start in starts):
            self._fail('request response timeout')
        if (self.pending and self.pending.expires_ns is not None
                and now_ns >= self.pending.expires_ns):
            # A finite motion request is now unusable. Supersede its ACK and
            # unsent work with STOP, retaining the independent encoder cache.
            self.stop_request(now_ns)
        if self.transfer and not self.transfer.applied and now_ns-self._transfer_since_ns >= 1_000_000_000:
            self._fail('CONFIG total transfer timeout')

    def _prefix(self) -> bytes:
        if not self.epoch:
            raise ProtocolFault('current feedback/epoch required')
        return self._identity()+struct.pack('<Q', self.epoch)

    def _command(self, kind: Kind, body: bytes, now_ns: int, *, expires_ns: int | None = None) -> Frame:
        self._idle(now_ns)
        frame = self._request(kind, body, now_ns)
        self.pending = _Pending(frame, now_ns, self.epoch, self.state, expires_ns)
        return frame

    def config_request(self, config: DriveConfigBlob, now_ns: int) -> Frame:
        self._idle(now_ns)
        if self.state != 0:
            raise ProtocolFault('CONFIG requires DISARMED feedback')
        if self.sequence >= (1 << 64)-1:
            self._fail('sequence exhausted; new session required')
        self._prefix()
        if self.transfer is None or self.transfer.applied is not None:
            self.transfer = ConfigTransfer(config, boot_id=self.hello.boot_id,
                session_id=self.session_id, arm_epoch=self.epoch, first_sequence=self.sequence+1)
            self.config = config
            self.config_confirmed = False
            self._transfer_since_ns = now_ns
        elif config != self.config:
            raise ProtocolFault('CONFIG transaction cannot change blob')
        self.check_timeout(now_ns)
        frame = self.transfer.request()
        if frame.sequence != self.sequence+1:
            self._fail('CONFIG request sequence discontinuity')
        self.sequence = frame.sequence
        self.pending = _Pending(frame, now_ns, self.epoch, self.state)
        return frame

    def stop_request(self, now_ns: int) -> Frame:
        self._now(now_ns)
        if self.pending and self.pending.frame.kind == Kind.STOP:
            raise ProtocolFault('STOP already pending')
        if self.transfer:
            self.transfer.abort('explicit STOP')
            self.transfer = None
        self.pending = self.pending_sync = None
        stopped = self.observation if self._read_only_stopped(self.observation) else None
        self.config_confirmed = False
        self._armed_epoch = 0
        self.observation = stopped
        return self._command(Kind.STOP, self._identity(), now_ns)

    def _read_only_stopped(self, observation: ControlObservation | None) -> bool:
        if observation is None:
            return False
        f = observation.feedback
        return bool(self.state == f.state == 3 and self.device_fault == f.fault
            and f.fault in (1, 2, 3, 4, 5)
            and f.arm_epoch == self.epoch and f.flags & HEALTHY and f.measurement_metadata
            and not f.left_output_ppm and not f.right_output_ppm
            and not self.config_confirmed and not observation.config_confirmed
            and not observation.post_commit_baseline)

    def clear_request(self, now_ns: int) -> Frame:
        self._idle(now_ns)
        if self.state != 3 or self.latest(now_ns) is None:
            raise ProtocolFault('CLEAR requires fresh healthy stopped acquisition')
        return self._command(Kind.CLEAR_STOP, self._prefix(), now_ns)

    def confirm_request(self, config: DriveConfigBlob, now_ns: int) -> Frame:
        self._idle(now_ns)
        if self.state != 0:
            raise ProtocolFault('CONFIRM requires DISARMED state')
        body = self._prefix()+struct.pack('<4I', 4, config.revision, config.crc32, len(config.data))
        self.config = config
        self.config_confirmed = False
        return self._command(Kind.CONFIG, body, now_ns)

    def _timed_body(self, issued_ns: int, expires_ns: int, now_ns: int) -> bytes:
        if not self.config or not self.config_confirmed:
            raise ProtocolFault('acknowledged CONFIG required')
        _u64(issued_ns, 'original decision'); _u64(expires_ns, 'original expiry')
        maximum_lease_us = struct.unpack_from('<I', self.config.data, 104)[0]
        if issued_ns > now_ns or expires_ns <= issued_ns or expires_ns-issued_ns > maximum_lease_us*1000:
            raise MappingUnavailable('invalid original decision/lease')
        lower, _ = self.clock.bounds(issued_ns, now_ns=now_ns)
        issued_us = (issued_ns+lower)//1000
        expires_us = self.clock.deadline_us(expires_ns, now_ns=now_ns)
        if not 0 <= issued_us < expires_us or expires_us-issued_us > maximum_lease_us:
            raise MappingUnavailable('mapped lease outside CONFIG bounds')
        return self._prefix()+struct.pack('<IIQQ', self.config.revision, self.config.crc32,
                                         issued_us, expires_us)

    def arm_request(self, *, issued_ns: int, expires_ns: int, now_ns: int) -> Frame:
        self._idle(now_ns)
        observation = self.latest(now_ns)
        if (self.state != 0 or observation is None
                or observation.earliest_capture_ns <= self._baseline_after_ns):
            raise ProtocolFault('ARM requires a new post-commit healthy baseline')
        return self._command(Kind.ARM_ZERO, self._timed_body(issued_ns, expires_ns, now_ns),
                             now_ns, expires_ns=expires_ns)

    def goal_request(self, left_mps: float, right_mps: float, *, issued_ns: int,
                     expires_ns: int, now_ns: int, transition_until_ns: int | None = None) -> Frame:
        self._idle(now_ns)
        if self.state not in (1, 2) or self.latest(now_ns) is None:
            raise ProtocolFault('GOAL requires an armed, fresh session')
        body = self._timed_body(issued_ns, expires_ns, now_ns)
        maximum, minimum = struct.unpack_from('<2d', self.config.data, 72)
        transition = b''
        if transition_until_ns is not None:
            _u64(transition_until_ns, 'original transition expiry', positive=True)
            if expires_ns > transition_until_ns:
                raise MappingUnavailable('goal cannot extend original transition')
            transition = struct.pack('<Q', self.clock.deadline_us(transition_until_ns, now_ns=now_ns))
        speeds = []
        for speed in (left_mps, right_mps):
            if (isinstance(speed, bool) or not isinstance(speed, (int, float))
                    or not math.isfinite(speed) or abs(speed) > maximum
                    or (speed and abs(speed) < minimum and not transition)):
                raise ValueError('wheel target outside CONFIG envelope')
            value = math.trunc(speed*1_000_000)  # Never increase magnitude by rounding.
            if abs(value) > 0x7fffffff or (value and abs(value)/1_000_000 < minimum and not transition):
                raise ValueError('quantized wheel target outside CONFIG envelope')
            speeds.append(value)
        frame = self._command(Kind.GOAL, body+struct.pack('<ii', *speeds)+transition,
                              now_ns, expires_ns=expires_ns)
        self._last_goal_sequence = frame.sequence
        return frame

    def final_request(self, command: FinalActuation, *, now_ns: int) -> Frame:
        """Translate a canonical final decision, retaining its original times.

        Owner-side operation only, after the bounded L12 handoff. Does not ARM
        or select motion. The current endpoint remains motor-disabled.
        """
        if not isinstance(command, FinalActuation):
            raise TypeError('final command must be FinalActuation')
        if not command.enabled:
            return self.stop_request(now_ns)
        target = command.wheel_servo
        if target is None:
            raise ProtocolFault('Pico servo endpoint cannot accept normalized duty')
        return self.goal_request(target.left_mps, target.right_mps,
            issued_ns=target.issued_monotonic_ns, expires_ns=target.valid_until_ns,
            transition_until_ns=target.velocity_transition_until_ns, now_ns=now_ns)

    def ingest(self, frame: Frame, receipt_ns: int):
        self._now(receipt_ns)
        self.check_timeout(receipt_ns)
        if frame.kind in (Kind.HELLO, Kind.TIME_SYNC):
            return super().ingest(frame, receipt_ns)
        if self.hello is None:
            return
        try:
            if len(frame.payload) < 16:
                self._fail('short control identity')
            boot, session = struct.unpack_from('<QQ', frame.payload)
            if session != self.session_id:
                return
            if boot != self.hello.boot_id:
                self._fail('MCU boot changed; explicit new session required')
            if frame.kind == Kind.FEEDBACK:
                self._feedback(frame, receipt_ns)
            elif frame.kind == Kind.ACK:
                self._ack(frame, receipt_ns)
        except (struct.error, ProtocolFault) as error:
            if self.fault:
                raise
            self._fail(str(error))

    def _feedback(self, frame: Frame, receipt_ns: int):
        previous_observation = self.observation
        if len(frame.payload) not in (100, 156, 160):
            self._fail('control feedback length')
        *values, reserved = _FEEDBACK.unpack(frame.payload[:88])
        extension = (() if len(frame.payload) == 100
                     else (*_MEASUREMENT.unpack(frame.payload[100:156]), True))
        fb = ControlFeedback(frame.sequence, *values, *_CONFIG.unpack(frame.payload[88:100]), *extension)
        if len(frame.payload) == 160:
            detail, = struct.unpack('<I', frame.payload[156:160])
            if not 0 < detail < 512 or fb.fault != 3 or fb.state != 3:
                self._fail('invalid acquisition fault detail')
            fb = replace(fb, acquisition_fault_detail=detail)
        allowed_flags = 31 if self.EXPECTED_CAPABILITIES & 1 else 15
        if (reserved or not fb.arm_epoch or fb.flags & ~allowed_flags or not fb.flags & GRAY_MONITOR
                or fb.state not in (0, 1, 2, 3) or not 0 <= fb.fault <= 7
                or (fb.state != 3 and fb.fault) or (fb.state == 3 and not fb.fault)
                or max(fb.left_edge_us, fb.right_edge_us) > fb.capture_us
                or (fb.flags & HEALTHY and not fb.capture_us)
                or (fb.config_revision == 0 and (fb.config_crc32 or fb.config_length))
                or (fb.config_revision and not 124 <= fb.config_length <= 2200)):
            self._fail('invalid control feedback')
        if fb.flags & 16 and fb.state not in (1,2):
            self._fail('motor enabled outside armed state')
        if fb.measurement_metadata:
            if max(abs(fb.left_output_ppm), abs(fb.right_output_ppm)) > 1_000_000:
                self._fail('invalid applied output evidence')
            for side, bit in (('left', 2), ('right', 4)):
                start, end = (getattr(fb, f'{side}_window_{part}_us') for part in ('start', 'end'))
                if (not 0 <= start <= end <= getattr(fb, f'{side}_edge_us')
                        or (fb.flags & bit and not 0 < start < end)):
                    self._fail('invalid MCU velocity measurement window')
        if fb.arm_epoch < self.epoch:
            return
        if self.pending and self.pending.frame.kind == Kind.STOP and fb.state in (1, 2):
            # A partial telemetry frame must finish before STOP's ACK. It may
            # describe the previously armed model even after local revocation.
            return
        previous = self.feedback
        if previous is not None:
            if fb.sequence <= previous.sequence:
                return
            if fb.capture_us < previous.capture_us or fb.arm_epoch < previous.arm_epoch:
                self._fail('MCU measurement/epoch regression')
            if (fb.arm_epoch == previous.arm_epoch and fb.state in (1, 2)
                    and previous.state in (1, 2) and fb.applied_sequence < previous.applied_sequence):
                self._fail('applied sequence regression')
        arm_pending = (self.pending is not None and self.pending.frame.kind == Kind.ARM_ZERO
                       and self.pending.epoch == fb.arm_epoch and fb.state == 1
                       and fb.applied_sequence == 0)
        if fb.state in (1, 2) and (not self.config_confirmed
                or (self._armed_epoch != fb.arm_epoch and not arm_pending)
                or fb.applied_sequence > self._last_goal_sequence):
            self._fail('unexpected armed control feedback')
        if self.config_confirmed and (fb.config_revision, fb.config_crc32, fb.config_length) != self._expected_config():
            self._fail('applied CONFIG changed')
        if fb.arm_epoch > self.epoch or fb.state == 3:
            self.config_confirmed = False
            self._armed_epoch = 0
        self.epoch, self.state, self.device_fault = fb.arm_epoch, fb.state, fb.fault
        self.feedback, self.receipt_ns = fb, receipt_ns
        self.observation = None
        self._close_observation(receipt_ns)
        if self.observation is None and previous_observation is not None:
            old = previous_observation.feedback
            # A newly received sample may await a usable clock mapping. Keep
            # the already qualified snapshot only for its original age budget
            # and unchanged health/permission; never retime it to the new RX.
            unchanged = ('boot_id', 'session_id', 'arm_epoch', 'state', 'fault',
                         'flags', 'config_revision', 'config_crc32', 'config_length',
                         'measurement_metadata')
            speed_valid = ((fb.left_speed_um_s, fb.right_speed_um_s)
                           == (old.left_speed_um_s, old.right_speed_um_s)
                           if self.config is None else
                           max(abs(fb.left_speed_um_s), abs(fb.right_speed_um_s))
                           <= struct.unpack_from('<d', self.config.data, 88)[0]*1_000_000)
            if (fb.flags & HEALTHY
                    and all(getattr(fb, name) == getattr(old, name) for name in unchanged)
                    and speed_valid
                    and self.config_confirmed == previous_observation.config_confirmed
                    and previous_observation.receipt_ns <= receipt_ns
                    and 0 <= receipt_ns-previous_observation.earliest_capture_ns <= 100_000_000):
                self.observation = previous_observation
        # Acquisition is independent of permission. ACKs, STOP and lease
        # changes may revoke command readiness, never the encoder count stream.
        # A newly invalid/unmapped measurement revokes the sensor cache too.
        self._measurement = self.observation

    def _expected_config(self) -> tuple[int, int, int]:
        if self.config is None:
            raise ProtocolFault('expected CONFIG missing')
        return self.config.revision, self.config.crc32, len(self.config.data)

    def _ack(self, frame: Frame, receipt_ns: int):
        pending = self.pending
        if pending is None or frame.sequence != pending.frame.sequence:
            return  # Includes the ACK superseded by a restrictive STOP.
        ack = ControlAck(*_ACK.unpack(frame.payload))
        if (pending.frame.kind in (Kind.ARM_ZERO, Kind.GOAL)
                and ack.request_kind == pending.frame.kind and ack.result in (2, 3)
                and not ack.reserved and ack.baseline_ready in (0, 1)
                and not ack.staged_bytes and not ack.transaction_id
                and ack.state == 3 and ack.fault in (2, 3, 4, 5)
                and ack.arm_epoch == pending.epoch+1
                and (ack.revision, ack.crc32, ack.length) == self._expected_config()):
            # Lease, acquisition, timing or missing-edge revocation can race
            # an in-flight goal. The rejection confirms zero authority, not a
            # corrupt USB session. STOP/feedback proves the new generation;
            # only new healthy acquisition can permit a later recovery.
            self.stop_request(receipt_ns)
            return
        if (ack.result or ack.request_kind != pending.frame.kind or ack.reserved
                or ack.baseline_ready not in (0, 1) or not ack.arm_epoch
                or ack.arm_epoch < self.epoch):
            self._fail(f'control ACK rejected or invalid (result={ack.result}, '
                       f'kind={ack.request_kind}, state={ack.state}, fault={ack.fault})')
        kind = pending.frame.kind
        if kind == Kind.CONFIG and self.transfer is not None and self.transfer.pending is not None:
            applied = self.transfer.accept(frame)
            if applied:
                self.config_confirmed = True
                self._baseline_after_ns = receipt_ns
        else:
            if ack.staged_bytes or ack.transaction_id:
                self._fail('unexpected CONFIG staging in ACK')
            expected_epoch = pending.epoch
            if kind == Kind.STOP:
                expected_epoch += int(pending.state != 3)
                if ack.arm_epoch < expected_epoch or ack.state != 3 or not 1 <= ack.fault <= 7:
                    self._fail('STOP not acknowledged')
                self.stopped_epoch = ack.arm_epoch
            else:
                if kind == Kind.CLEAR_STOP:
                    expected_epoch += 1
                expected_state = {Kind.CLEAR_STOP: 0, Kind.CONFIG: 0, Kind.ARM_ZERO: 1, Kind.GOAL: 2}[kind]
                if ack.arm_epoch != expected_epoch or ack.state != expected_state or ack.fault:
                    self._fail('control ACK state/epoch mismatch')
                if kind in (Kind.CONFIG, Kind.ARM_ZERO, Kind.GOAL):
                    if (ack.revision, ack.crc32, ack.length) != self._expected_config():
                        self._fail('control ACK CONFIG mismatch')
                if kind == Kind.CLEAR_STOP:
                    if ack.baseline_ready:
                        self._fail('CLEAR ACK cannot have a post-clear baseline')
                    self._baseline_after_ns = receipt_ns
                elif kind == Kind.CONFIG:
                    self.config_confirmed = True
                elif kind == Kind.ARM_ZERO:
                    self._armed_epoch = ack.arm_epoch
                    self._last_goal_sequence = 0
                if kind in (Kind.ARM_ZERO, Kind.GOAL):
                    self._lease_expires_ns = pending.expires_ns
        self.epoch, self.state, self.device_fault = ack.arm_epoch, ack.state, ack.fault
        self.last_ack = ack
        self.pending = None
        if self.observation and self.observation.feedback.arm_epoch < self.epoch:
            self.observation = None

    def _close_observation(self, now_ns: int):
        super()._close_observation(now_ns)
        if self.observation:
            old = self.observation
            windows = {}
            f = old.feedback
            for side, bit in (('left', 2), ('right', 4)):
                window = None
                if f.measurement_metadata and f.flags & bit:
                    try:
                        window = tuple(bound for part in ('start', 'end')
                            for bound in self.clock.historical_bounds(
                                getattr(f, f'{side}_window_{part}_us'),
                                capture_us=f.capture_us,
                                capture_bounds=(old.earliest_capture_ns, old.latest_capture_ns)))
                    except MappingUnavailable:
                        pass  # Count/capture remain usable; joint timing does not.
                windows[f'{side}_window_host_ns'] = window
            self.observation = ControlObservation(old.feedback, old.receipt_ns,
                old.earliest_capture_ns, old.latest_capture_ns, old.mapping_revision,
                self.config_confirmed,
                self.config_confirmed and old.earliest_capture_ns > self._baseline_after_ns,
                **windows)

    def latest(self, now_ns: int) -> ControlObservation | None:
        result = super().latest(now_ns)
        if (result is None or result.feedback.arm_epoch != self.epoch
                or (self.state in (1, 2) and now_ns >= self._lease_expires_ns)
                or (self.pending and self.pending.frame.kind == Kind.STOP
                    and not self._read_only_stopped(result))):
            return None
        return result

    def latest_measurement(self, now_ns: int) -> ControlObservation | None:
        """Original healthy acquisition; never a command/ARM readiness check."""
        self._now(now_ns)
        result = self._measurement
        if (self.fault or self.hello is None or result is None
                or not 0 <= now_ns-result.earliest_capture_ns <= 100_000_000):
            return None
        return result


class PicoControlOwner:
    """A 64-byte/poll pump for an already supplied nonblocking transport.

    The session creates explicit commands; this pump sends each once. Only
    HELLO/TIME_SYNC are automatic. STOP replaces unsent work and follows any
    partial frame. The production PicoDriveProcess runs this outside control.
    """
    def __init__(self, transport: NonblockingTransport, session: PicoControlSession,
                 *, monotonic_ns=time.monotonic_ns):
        self.transport, self.session, self.clock = transport, session, monotonic_ns
        self.parser = WireParser()
        self._tx, self._offset, self._tx_since = b'', 0, 0
        self._started = self._closed = self._stop_requested = False
        self._sent_sequence = self._next_sync = 0
        self._stop_identity = (None if session.hello is None else
                               (session.hello.boot_id, session.session_id))
        self._shutdown_stop_acknowledged = False

    def request_stop(self):
        self._stop_requested = True

    def poll(self) -> ControlObservation | None:
        if self._closed:
            raise ProtocolFault('owner closed')
        try:
            now = self.clock()
            if self.session.hello is not None:
                self._stop_identity = (self.session.hello.boot_id, self.session.session_id)
            if self._stop_requested and self.session.hello:
                if not (self.session.pending and self.session.pending.frame.kind == Kind.STOP):
                    self.session.stop_request(now)
                self._stop_requested = False
                if not self._offset and (self.session.pending.frame.sequence > self._sent_sequence):
                    self._tx = b''
            self.session.check_timeout(now)
            if (self._tx and not self._offset and self.session.pending
                    and self.session.pending.frame.kind == Kind.STOP
                    and self.session.pending.frame.sequence > self._sent_sequence):
                self._tx = b''
            if self._tx and now-self._tx_since >= 100_000_000:
                raise ProtocolFault('TX backpressure timeout')
            if not self._tx:
                frame = None
                if not self._started:
                    frame = self.session.hello_request(now)
                    self._started = True
                elif self.session.pending:
                    candidate = self.session.pending.frame
                    if candidate.sequence > self._sent_sequence:
                        frame = candidate
                elif (self.session.hello and self.session.pending_sync is None and now >= self._next_sync
                      and not (self.session.transfer and not self.session.transfer.applied)):
                    frame = self.session.sync_request(now)
                    self._next_sync = now+250_000_000
                if frame:
                    self._tx, self._offset, self._tx_since = encode_frame(frame), 0, now
                    self._sent_sequence = frame.sequence
            if self._tx:
                part = self._tx[self._offset:self._offset+64]
                written = self.transport.write(part)
                if type(written) is not int or not 0 <= written <= len(part):
                    raise ProtocolFault('invalid nonblocking write result')
                self._offset += written
                if self._offset == len(self._tx):
                    self._tx, self._offset = b'', 0
            data = self.transport.read(64)
            if type(data) is not bytes or len(data) > 64:
                raise ProtocolFault('invalid bounded read result')
            received = self.clock()
            for frame in self.parser.feed(data):
                self.session.ingest(frame, received)
                if self.session.hello is not None:
                    self._stop_identity = (self.session.hello.boot_id, self.session.session_id)
            return self.session.latest_measurement(received)
        except (OSError, ValueError) as error:
            self.session.fault = str(error)
            self.stop_and_close(timeout_s=.1, poll_interval_s=.0001)
            raise

    def stop_and_close(self, *, timeout_s: float, poll_interval_s: float) -> bool:
        """Best-effort restrictive STOP, including after a session exception.

        The previously validated HELLO identity is sufficient for STOP, which
        requires neither clock mapping nor an armed permission. No session is
        reopened and no positive request is generated. A correlated STOP ACK
        confirms the latch, not physical output application.
        """
        if self._closed:
            return self._shutdown_stop_acknowledged
        try:
            if (not math.isfinite(timeout_s) or timeout_s <= 0
                    or not math.isfinite(poll_interval_s) or poll_interval_s <= 0
                    or self._stop_identity is None):
                return False
            boot, session_id = self._stop_identity
            last_sequence = max(self.session.sequence, self._sent_sequence)
            if last_sequence >= (1 << 64)-1:
                return False
            sequence = last_sequence+1
            minimum_epoch = (self.session.epoch+int(self.session.state != 3)
                             if self.session.epoch else 1)
            stop = Frame(Kind.STOP, sequence, struct.pack('<QQ', boot, session_id))
            # Preserve framing only for a prefix already put on the wire.
            # Unsent positive work is discarded before restrictive shutdown.
            remaining = self._tx[self._offset:] if self._offset else b''
            wire = remaining + encode_frame(stop)
            self._tx, self._offset = b'', 0
            self.session.config_confirmed = False
            self.session.observation = None
            self.session._armed_epoch = 0
            offset = 0
            deadline = time.monotonic()+timeout_s
            while time.monotonic() < deadline:
                if offset < len(wire):
                    part = wire[offset:offset+64]
                    written = self.transport.write(part)
                    if type(written) is not int or not 0 <= written <= len(part):
                        return False
                    offset += written
                data = self.transport.read(64)
                if type(data) is not bytes or len(data) > 64:
                    return False
                for response in self.parser.feed(data):
                    if response.kind != Kind.ACK or response.sequence != sequence:
                        continue
                    if len(response.payload) != _ACK.size:
                        continue
                    ack = ControlAck(*_ACK.unpack(response.payload))
                    if (offset == len(wire) and (ack.boot_id, ack.session_id) == (boot, session_id)
                            and ack.request_kind == Kind.STOP and not ack.result and not ack.reserved
                            and ack.state == 3 and 1 <= ack.fault <= 7
                            and ack.arm_epoch >= minimum_epoch and ack.baseline_ready in (0,1)
                            and not ack.transaction_id and not ack.staged_bytes):
                        self._shutdown_stop_acknowledged = True
                        return True
                time.sleep(min(poll_interval_s, max(0., deadline-time.monotonic())))
            return False
        except BaseException:
            return False
        finally:
            # Cleanup must not mask the error that caused shutdown.
            try:
                self.close()
            except BaseException:
                pass

    def close(self):
        if not self._closed:
            self._closed = True
            self._tx = b''
            if self.session.transfer:
                self.session.transfer.abort('owner closed')
            self.session.pending = None
            self.session.pending_hello = self.session.pending_sync = self.session.pending_stop = None
            self.session.config_confirmed = False
            self.session.hello = self.session.feedback = self.session.observation = None
            self.session._measurement = None
            self.session.fault = self.session.fault or 'owner closed'
            self.transport.close()
