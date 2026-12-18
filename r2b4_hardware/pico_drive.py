"""Experimental motor-disabled Pico transport; not wired into production V3.

Codec, conservative clock intervals and a bounded single-owner I/O pump. No
device discovery/open, process restart, ARM/GOAL submission or motor capability.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import os
import secrets
import struct
import time
from typing import Protocol
import zlib

from r2b4_hardware._vendor import cobs

MAX_PAYLOAD = 232
MAX_WIRE = 254
MAX_FEED = 512
_HEADER = struct.Struct('<2sBBHHQ')
_HELLO = struct.Struct('<QQ8s32sQQII')
_FEEDBACK = struct.Struct('<QQQQQqqQQiiIBBH')
_SYNC = struct.Struct('<QQQQQ')
_ACK = struct.Struct('<QQQII')
_U64_MAX = (1 << 64)-1
HEALTHY, LEFT_VELOCITY, RIGHT_VELOCITY, GRAY_MONITOR, MOTOR_ENABLED = 1, 2, 4, 8, 16


class Kind(IntEnum):
    HELLO = 1
    TIME_SYNC = 2
    STOP = 3
    FEEDBACK = 4
    ACK = 5
    CONFIG = 6
    ARM_ZERO = 7
    GOAL = 8
    CLEAR_STOP = 9
    TRACE = 10


class ProtocolFault(ValueError):
    pass


class MappingUnavailable(ValueError):
    pass


def _u64(value: int, name: str, *, positive: bool = False) -> int:
    if type(value) is not int or not int(positive) <= value <= _U64_MAX:
        raise ValueError(f'{name} must be a {"positive " if positive else ""}uint64')
    return value


@dataclass(frozen=True, slots=True)
class Frame:
    kind: Kind
    sequence: int
    payload: bytes

    def __post_init__(self):
        if type(self.kind) is not Kind or type(self.payload) is not bytes or len(self.payload) > MAX_PAYLOAD:
            raise ValueError('invalid frame kind or bounded payload')
        _u64(self.sequence, 'sequence', positive=True)


def encode_frame(frame: Frame) -> bytes:
    raw = _HEADER.pack(b'R2', 1, frame.kind, len(frame.payload), 0, frame.sequence)+frame.payload
    return cobs.encode(raw+struct.pack('<I', zlib.crc32(raw)))+b'\0'


def decode_frame(encoded: bytes) -> Frame:
    """Decode one delimited frame, rejecting before any session mutation."""
    if type(encoded) is not bytes or not 2 <= len(encoded) <= MAX_WIRE or encoded[-1] != 0:
        raise ProtocolFault('frame size or delimiter')
    try:
        raw = cobs.decode(encoded[:-1])
        if not 20 <= len(raw) <= 252:
            raise ValueError('raw size')
        magic, version, kind, length, reserved, sequence = _HEADER.unpack_from(raw)
        if (magic != b'R2' or version != 1 or reserved or len(raw) != 20+length
                or zlib.crc32(raw[:-4]) != struct.unpack_from('<I', raw, len(raw)-4)[0]):
            raise ValueError('header, length or CRC')
        return Frame(Kind(kind), sequence, raw[16:-4])
    except (ValueError, cobs.DecodeError, struct.error) as error:
        raise ProtocolFault(str(error)) from error


class WireParser:
    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False
        self.invalid_frames = self.oversized_frames = 0

    def feed(self, data: bytes) -> tuple[Frame, ...]:
        if type(data) is not bytes or len(data) > MAX_FEED:
            raise ValueError('RX chunk exceeds budget')
        frames = []
        for byte in data:
            if byte:
                if not self.discarding:
                    if len(self.buffer) == MAX_WIRE-1:
                        self.buffer.clear()
                        self.discarding = True
                        self.oversized_frames = min((1 << 32)-1, self.oversized_frames+1)
                    else:
                        self.buffer.append(byte)
            else:
                if self.buffer and not self.discarding:
                    try:
                        frames.append(decode_frame(bytes(self.buffer)+b'\0'))
                    except ProtocolFault:
                        self.invalid_frames = min((1 << 32)-1, self.invalid_frames+1)
                self.buffer.clear()
                self.discarding = False
        return tuple(frames)


CLOCK_MAXIMUM_UNCERTAINTY_NS = 2_000_000
DEADLINE_REACTION_GUARD_US = 1200


class ClockInterval:
    """MCU-minus-host offset interval; no symmetric transport assumption.

    drift_ppm is an explicit engineering bound, still requiring physical
    validation. MCU timestamps are microsecond-quantized. All math is integer.
    """
    def __init__(self, *, drift_ppm: int = 100, maximum_age_ns: int = 1_000_000_000,
                 maximum_uncertainty_ns: int = CLOCK_MAXIMUM_UNCERTAINTY_NS):
        if type(drift_ppm) is not int or not 0 <= drift_ppm <= 10_000:
            raise ValueError('invalid drift bound')
        self.drift_ppm = drift_ppm
        self.maximum_age_ns = _u64(maximum_age_ns, 'mapping age', positive=True)
        self.maximum_uncertainty_ns = _u64(maximum_uncertainty_ns, 'uncertainty', positive=True)
        self.anchor_ns = self.lower_ns = self.upper_ns = None
        self.last_mcu_send_us = None
        self.revision = 0

    def _drift(self, duration_ns: int) -> int:
        return (abs(duration_ns)*self.drift_ppm+999_999)//1_000_000

    def observe(self, host_send_ns: int, mcu_receive_us: int, mcu_send_us: int, host_receive_ns: int):
        for name, value in (('host send', host_send_ns), ('MCU receive', mcu_receive_us),
                            ('MCU send', mcu_send_us), ('host receive', host_receive_ns)):
            _u64(value, name)
        if host_receive_ns < host_send_ns or mcu_send_us < mcu_receive_us:
            raise ProtocolFault('TIME_SYNC nonmonotonic timestamps')
        if self.last_mcu_send_us is not None and mcu_receive_us < self.last_mcu_send_us:
            self.anchor_ns = self.lower_ns = self.upper_ns = None
            raise ProtocolFault('TIME_SYNC MCU clock regression')
        margin = 1000+self._drift(host_receive_ns-host_send_ns)
        lower = mcu_send_us*1000-host_receive_ns-margin
        upper = mcu_receive_us*1000-host_send_ns+margin
        if self.anchor_ns is not None:
            if host_receive_ns < self.anchor_ns:
                raise ProtocolFault('TIME_SYNC host clock regression')
            drift = self._drift(host_receive_ns-self.anchor_ns)
            lower, upper = max(lower, self.lower_ns-drift), min(upper, self.upper_ns+drift)
        if lower > upper:
            # Inconsistent observations cannot leave the old mapping usable.
            self.anchor_ns = self.lower_ns = self.upper_ns = None
            raise ProtocolFault('TIME_SYNC inconsistent clock bounds')
        self.lower_ns, self.upper_ns, self.anchor_ns = lower, upper, host_receive_ns
        self.last_mcu_send_us = mcu_send_us
        self.revision += 1

    def bounds(self, at_ns: int, *, now_ns: int) -> tuple[int, int]:
        _u64(at_ns, 'mapping horizon'); _u64(now_ns, 'mapping now')
        if (self.anchor_ns is None or now_ns < self.anchor_ns
                or now_ns-self.anchor_ns > self.maximum_age_ns):
            raise MappingUnavailable('missing, regressed or stale clock mapping')
        drift = self._drift(at_ns-self.anchor_ns)
        lower, upper = self.lower_ns-drift, self.upper_ns+drift
        if upper-lower > self.maximum_uncertainty_ns:
            raise MappingUnavailable('clock uncertainty exceeds bound')
        return lower, upper

    def deadline_us(self, host_deadline_ns: int, *, now_ns: int, reaction_guard_us: int = DEADLINE_REACTION_GUARD_US) -> int:
        _u64(host_deadline_ns, 'host deadline')
        _u64(reaction_guard_us, 'reaction guard')
        if host_deadline_ns <= now_ns:
            raise MappingUnavailable('host deadline expired')
        # Qualify the current clock mapping. A long transition deadline can
        # have a wider future interval than a fresh measurement permits; its
        # conservative LOWER endpoint still expires the MCU permission early.
        # Applying the measurement-width gate at that future horizon used to
        # reject otherwise valid short leases carrying a longer transition.
        lower, _ = self.bounds(now_ns, now_ns=now_ns)
        lower -= self._drift(host_deadline_ns-now_ns)
        result = (host_deadline_ns+lower)//1000-reaction_guard_us
        if not 0 < result <= _U64_MAX:
            raise MappingUnavailable('deadline outside MCU clock range')
        return result

    def measurement_bounds(self, capture_us: int, *, receipt_ns: int, now_ns: int,
                           maximum_age_ns: int) -> tuple[int, int]:
        _u64(capture_us, 'capture'); _u64(receipt_ns, 'receipt')
        if now_ns < receipt_ns:
            raise MappingUnavailable('receipt in future')
        # Expand across the entire permitted historical measurement horizon.
        lo, hi = self.bounds(now_ns, now_ns=now_ns)
        margin = self._drift(maximum_age_ns)+1000
        earliest, latest = capture_us*1000-hi-margin, capture_us*1000-lo+margin
        if (earliest < 0 or earliest > receipt_ns or now_ns-earliest > maximum_age_ns
                or latest-earliest > self.maximum_uncertainty_ns):
            raise MappingUnavailable('measurement outside freshness/causality bound')
        return earliest, min(latest, receipt_ns)  # Intersect with receive causality.

    def historical_bounds(self, measurement_us: int, *, capture_us: int,
                          capture_bounds: tuple[int, int]) -> tuple[int, int]:
        """Map an older endpoint from an already closed capture interval.

        An old estimator endpoint is not a fresh capture. Bound elapsed host
        time using the same clock-rate limit, including both microsecond
        quantizations; never apply the capture freshness budget to its age.
        """
        _u64(measurement_us, 'historical measurement'); _u64(capture_us, 'capture')
        if measurement_us > capture_us:
            raise MappingUnavailable('historical measurement after capture')
        earliest_capture, latest_capture = capture_bounds
        delta = (capture_us-measurement_us)*1000
        scale = 1_000_000
        elapsed_min = max(0, delta-1000)*scale//(scale+self.drift_ppm)
        denominator = scale-self.drift_ppm
        elapsed_max = ((delta+1000)*scale+denominator-1)//denominator
        earliest, latest = earliest_capture-elapsed_max, latest_capture-elapsed_min
        if earliest < 0 or latest-earliest > self.maximum_uncertainty_ns:
            raise MappingUnavailable('historical measurement outside clock bound')
        return earliest, latest


@dataclass(frozen=True, slots=True)
class Hello:
    boot_id: int
    session_id: int
    board_id: bytes
    config_sha256: bytes
    left_step_pm: int
    right_step_pm: int
    firmware_abi: int
    capabilities: int


@dataclass(frozen=True, slots=True)
class Feedback:
    sequence: int
    boot_id: int
    session_id: int
    capture_us: int
    applied_sequence: int
    arm_epoch: int
    left_count: int
    right_count: int
    left_edge_us: int
    right_edge_us: int
    left_speed_um_s: int
    right_speed_um_s: int
    flags: int
    state: int
    fault: int


@dataclass(frozen=True, slots=True)
class ProbeObservation:
    feedback: Feedback
    receipt_ns: int
    earliest_capture_ns: int
    latest_capture_ns: int
    mapping_revision: int


class PicoProbeSession:
    """One explicit handshake. Identity/clock faults require a new owner."""
    EXPECTED_CAPABILITIES = 2
    def __init__(self, board_id: bytes, config_sha256: bytes, *, session_id: int | None = None,
                 clock: ClockInterval | None = None):
        if type(board_id) is not bytes or len(board_id) != 8 or not any(board_id):
            raise ValueError('expected unique board id must be eight bytes')
        if type(config_sha256) is not bytes or len(config_sha256) != 32:
            raise ValueError('expected encoder config hash must be 32 bytes')
        self.board_id, self.config_sha256 = board_id, config_sha256
        self.session_id = _u64(session_id if session_id is not None else secrets.randbits(64) or 1,
                               'session', positive=True)
        self.clock = clock or ClockInterval()
        self.hello: Hello | None = None
        self.feedback: Feedback | None = None
        self.observation: ProbeObservation | None = None
        self.fault = ''
        self.sequence = self._last_now_ns = 0
        self.pending_hello = self.pending_sync = self.pending_stop = None
        self.stopped_epoch = 0
        self.receipt_ns = 0

    def _now(self, now_ns: int):
        _u64(now_ns, 'owner time')
        if self.fault:
            raise ProtocolFault(self.fault)
        if now_ns < self._last_now_ns:
            self._fail('host clock regression')
        self._last_now_ns = now_ns

    def _fail(self, reason: str):
        self.fault = reason
        self.hello = self.feedback = self.observation = None
        self.pending_hello = self.pending_sync = self.pending_stop = None
        self.clock = ClockInterval(drift_ppm=self.clock.drift_ppm,
            maximum_age_ns=self.clock.maximum_age_ns,
            maximum_uncertainty_ns=self.clock.maximum_uncertainty_ns)
        raise ProtocolFault(reason)

    def _request(self, kind: Kind, payload: bytes, now_ns: int) -> Frame:
        self._now(now_ns)
        if self.sequence == _U64_MAX:
            self._fail('sequence exhausted; new session required')
        self.sequence += 1
        return Frame(kind, self.sequence, payload)

    def hello_request(self, now_ns: int) -> Frame:
        if self.hello is not None or self.pending_hello is not None:
            raise ProtocolFault('HELLO already issued')
        frame = self._request(Kind.HELLO, struct.pack('<Q', self.session_id), now_ns)
        self.pending_hello = (frame.sequence, now_ns)
        return frame

    def _identity(self) -> bytes:
        if self.hello is None:
            raise ProtocolFault('handshake required')
        return struct.pack('<QQ', self.hello.boot_id, self.session_id)

    def sync_request(self, now_ns: int) -> Frame:
        if self.pending_sync is not None:
            raise ProtocolFault('TIME_SYNC already pending')
        frame = self._request(Kind.TIME_SYNC, self._identity()+struct.pack('<Q', now_ns), now_ns)
        self.pending_sync = (frame.sequence, now_ns)
        return frame

    def stop_request(self, now_ns: int) -> Frame:
        if self.pending_stop is not None:
            raise ProtocolFault('STOP already pending')
        frame = self._request(Kind.STOP, self._identity(), now_ns)
        self.pending_sync = None
        previous_epoch = max(self.stopped_epoch, self.feedback.arm_epoch if self.feedback else 1)
        already_stopped = (self.stopped_epoch >= (self.feedback.arm_epoch if self.feedback else 1)
                           or (self.feedback is not None and self.feedback.state == 3))
        minimum_epoch = previous_epoch if already_stopped else previous_epoch+1
        self.pending_stop = (frame.sequence, now_ns, minimum_epoch)
        return frame

    def ingest(self, frame: Frame, receipt_ns: int):
        self._now(receipt_ns)
        try:
            if frame.kind == Kind.HELLO:
                if self.pending_hello is None or frame.sequence != self.pending_hello[0]:
                    return
                hello = Hello(*_HELLO.unpack(frame.payload))
                if hello.session_id != self.session_id:
                    return  # Old connection's response is never a handshake.
                if (not hello.boot_id or hello.board_id != self.board_id
                        or hello.config_sha256 != self.config_sha256 or hello.firmware_abi != 1
                        or hello.capabilities != self.EXPECTED_CAPABILITIES
                        or not hello.left_step_pm or not hello.right_step_pm):
                    self._fail('HELLO identity/config/capability mismatch')
                self.hello, self.pending_hello = hello, None
                return
            if self.hello is None:
                return
            if len(frame.payload) < 16:
                self._fail('short identity')
            boot, session = struct.unpack_from('<QQ', frame.payload)
            if session != self.session_id:
                return
            if boot != self.hello.boot_id:
                self._fail('MCU boot changed; explicit new session required')
            if frame.kind == Kind.TIME_SYNC:
                if self.pending_sync is None or frame.sequence != self.pending_sync[0]:
                    return
                _, _, sent, mcu_received, mcu_sent = _SYNC.unpack(frame.payload)
                if sent != self.pending_sync[1]:
                    self._fail('TIME_SYNC echo mismatch')
                self.clock.observe(sent, mcu_received, mcu_sent, receipt_ns)
                self.pending_sync = None
            elif frame.kind == Kind.FEEDBACK:
                *values, reserved = _FEEDBACK.unpack(frame.payload)
                fb = Feedback(frame.sequence, *values)
                if (reserved or not fb.arm_epoch or fb.applied_sequence or fb.flags & ~15
                        or fb.state not in (0, 3) or not 0 <= fb.fault <= 8
                        or not fb.flags & GRAY_MONITOR or max(fb.left_edge_us, fb.right_edge_us) > fb.capture_us
                        or (fb.flags & HEALTHY and (not fb.capture_us or fb.fault not in (0, 1)))):
                    self._fail('invalid motor-disabled feedback')
                if fb.arm_epoch < self.stopped_epoch:
                    return
                if self.feedback is not None:
                    if fb.sequence <= self.feedback.sequence:
                        return
                    if fb.capture_us < self.feedback.capture_us or fb.arm_epoch < self.feedback.arm_epoch:
                        self._fail('MCU measurement/epoch regression')
                self.feedback, self.receipt_ns = fb, receipt_ns
                self.observation = None  # Closed once below; later sync cannot rewrite it.
                self._close_observation(receipt_ns)
            elif frame.kind == Kind.ACK:
                _, _, epoch, result, requested = _ACK.unpack(frame.payload)
                if self.pending_stop is not None and frame.sequence == self.pending_stop[0]:
                    if result or requested != Kind.STOP or epoch < self.pending_stop[2]:
                        self._fail('STOP not acknowledged')
                    self.stopped_epoch = max(epoch, self.stopped_epoch)
                    if self.observation is not None and self.observation.feedback.arm_epoch < epoch:
                        self.observation = None
                    self.pending_stop = None
        except (struct.error, ProtocolFault) as error:
            if self.fault:
                raise
            self._fail(str(error))

    def _close_observation(self, now_ns: int):
        if self.feedback is None or not self.feedback.flags & HEALTHY:
            return
        try:
            earliest, latest = self.clock.measurement_bounds(self.feedback.capture_us,
                receipt_ns=self.receipt_ns, now_ns=now_ns, maximum_age_ns=100_000_000)
        except MappingUnavailable:
            return
        self.observation = ProbeObservation(self.feedback, self.receipt_ns, earliest, latest, self.clock.revision)

    def latest(self, now_ns: int) -> ProbeObservation | None:
        self._now(now_ns)
        result = self.observation
        if result is None or now_ns-result.earliest_capture_ns > 100_000_000:
            return None
        # This immutable observation was qualified at acquisition closure.
        # Later sync uncertainty does not change that original evidence. New
        # motor deadlines separately require a qualified CURRENT mapping.
        return result


class NonblockingTransport(Protocol):
    def read(self, size: int) -> bytes: ...
    def write(self, data: bytes) -> int: ...
    def close(self) -> None: ...


class FdTransport:
    """Take ownership of an already identified, configured nonblocking fd."""
    def __init__(self, fd: int):
        if os.get_blocking(fd):
            raise ValueError('Pico fd must be nonblocking')
        self.fd = fd

    def read(self, size: int) -> bytes:
        try:
            data = os.read(self.fd, size)
        except BlockingIOError:
            return b''
        if not data:
            raise ConnectionError('Pico transport EOF')
        return data

    def write(self, data: bytes) -> int:
        try:
            return os.write(self.fd, data)
        except BlockingIOError:
            return 0

    def close(self):
        os.close(self.fd)


class PicoProbeOwner:
    """At most one partial TX frame plus a STOP latch; 64-byte RX/TX per poll.

    Own this pump outside the control interpreter. It is deliberately not yet a
    production process/provider and cannot submit a motor command. No retries,
    reconnect or implicit fault clearing. Injected transport must not block.
    """
    def __init__(self, transport: NonblockingTransport, session: PicoProbeSession, *, monotonic_ns=time.monotonic_ns):
        self.transport, self.session, self.clock = transport, session, monotonic_ns
        self.parser = WireParser()
        self._tx, self._offset, self._tx_since = b'', 0, 0
        self._started = self._stop_requested = self._closed = False
        self._next_sync = 0

    def request_stop(self):
        self._stop_requested = True
        if self._offset == 0 and self.session.hello is not None:
            self._tx = b''  # An unsent sync must not precede STOP.

    def poll(self):
        if self._closed:
            raise ProtocolFault('owner closed')
        try:
            now = self.clock()
            self.session._now(now)
            if self._tx and now-self._tx_since >= 100_000_000:
                raise ProtocolFault('TX backpressure timeout')
            for pending in (self.session.pending_hello, self.session.pending_sync, self.session.pending_stop):
                if pending is not None and now-pending[1] >= 500_000_000:
                    raise ProtocolFault('request response timeout')
            if not self._tx:
                frame = None
                if not self._started:
                    frame = self.session.hello_request(now)
                    self._started = True
                elif self.session.hello is not None:
                    if self._stop_requested and self.session.pending_stop is None:
                        frame = self.session.stop_request(now)
                        self._stop_requested = False
                    elif self.session.pending_sync is None and now >= self._next_sync:
                        frame = self.session.sync_request(now)
                        self._next_sync = now+250_000_000
                if frame is not None:
                    self._tx, self._offset, self._tx_since = encode_frame(frame), 0, now
            if self._tx:
                remaining = self._tx[self._offset:self._offset+64]
                written = self.transport.write(remaining)
                if type(written) is not int or not 0 <= written <= len(remaining):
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
            return self.session.latest(received)
        except (OSError, ValueError) as error:
            self._tx = b''
            self.session.fault = str(error)
            self.session.hello = self.session.feedback = self.session.observation = None
            self.close()
            raise

    def close(self):
        if not self._closed:
            self._closed = True
            self.session.fault = self.session.fault or 'owner closed'
            self.session.hello = self.session.feedback = self.session.observation = None
            self.transport.close()
