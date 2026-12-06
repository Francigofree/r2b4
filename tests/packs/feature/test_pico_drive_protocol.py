"""Offline C/Python protocol, conservative clocks and nonblocking owner evidence."""
from dataclasses import FrozenInstanceError
import ctypes
from pathlib import Path
import random
import shutil
import socket
import struct
import subprocess
import zlib

import pytest

from v3._vendor import cobs
from v3.adapters.pico_drive import (
    ClockInterval, FdTransport, Frame, Kind, MappingUnavailable, PicoProbeOwner,
    PicoProbeSession, ProtocolFault, WireParser, decode_frame, encode_frame,
)

BOARD, HASH = b'12345678', b'\1'+bytes(31)


@pytest.fixture(scope='module')
def native(tmp_path_factory):
    cc = shutil.which('cc')
    if cc is None:
        pytest.skip('native C compiler required for firmware interoperability pack')
    root = Path(__file__).resolve().parents[3]/'firmware/pico_drive'
    output = tmp_path_factory.mktemp('pico_wire')/'fixture.so'
    subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wconversion', '-Wshadow',
        '-shared', '-fPIC', '-I', str(root/'include'), '-I', str(root/'vendor/cobs'),
        str(root/'src/drive_core.c'), str(root/'src/drive_protocol.c'),
        str(root/'vendor/cobs/cobs.c'), str(root/'tests/protocol_fixture.c'),
        '-lm', '-o', str(output)], check=True, capture_output=True, text=True)
    lib = ctypes.CDLL(str(output))
    pointer, size, u64 = ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint64
    lib.r2_fixture_reset.argtypes = [u64]
    lib.r2_fixture_feed.argtypes = [pointer, size, u64, u64, pointer, size]
    lib.r2_fixture_feed.restype = size
    lib.r2_fixture_roundtrip.argtypes = [pointer, size, pointer]
    lib.r2_fixture_roundtrip.restype = size
    lib.r2_fixture_feedback.argtypes = [u64, u64, ctypes.c_int64, ctypes.c_int64, ctypes.c_bool, pointer]
    lib.r2_fixture_feedback.restype = size
    return lib


@pytest.fixture
def device(native):
    native.r2_fixture_reset(123)
    return native


def exchange(device, data, received=5_000_000, sent=5_000_001):
    out = ctypes.create_string_buffer(4096)
    size = device.r2_fixture_feed(data, len(data), received, sent, out, len(out))
    assert size <= len(out)
    return out.raw[:size]


def telemetry(device, sequence=1, capture=5_002_000, left=-17, right=123, healthy=True):
    out = ctypes.create_string_buffer(254)
    size = device.r2_fixture_feedback(sequence, capture, left, right, healthy, out)
    return decode_frame(out.raw[:size])


def ready(device):
    session = PicoProbeSession(BOARD, HASH, session_id=456)
    request = session.hello_request(1_000_000_000)
    session.ingest(decode_frame(exchange(device, encode_frame(request))), 1_000_100_000)
    request = session.sync_request(1_001_000_000)
    response = exchange(device, encode_frame(request), 5_001_050, 5_001_060)
    session.ingest(decode_frame(response), 1_001_150_000)
    return session


def test_crc_and_cobs_published_vectors():
    assert zlib.crc32(b'123456789') == 0xcbf43926
    for raw, expected in ((b'', b'\1'), (b'\0', b'\1\1'),
                          (b'\x11\x22\0\x33', b'\3\x11\x22\2\x33')):
        assert cobs.encode(raw) == expected
        assert cobs.decode(expected) == raw


def test_all_payload_sizes_cross_language_exact_and_signed_extremes(device):
    rng = random.Random(1287)
    out = ctypes.create_string_buffer(254)
    for length in range(233):
        frame = Frame(Kind.GOAL, (1 << 64)-1, bytes(rng.randrange(256) for _ in range(length)))
        wire = encode_frame(frame)
        assert len(wire) <= 254 and b'\0' not in wire[:-1]
        size = device.r2_fixture_roundtrip(wire, len(wire), out)
        assert out.raw[:size] == wire
        assert decode_frame(wire) == frame
    session = ready(device)
    session.ingest(telemetry(device, left=-(1 << 63), right=(1 << 63)-1), 1_002_100_000)
    assert (session.feedback.left_count, session.feedback.right_count) == (-(1 << 63), (1 << 63)-1)
    assert (session.feedback.left_speed_um_s, session.feedback.right_speed_um_s) == (-123456, 250000)


@pytest.mark.parametrize('cut', range(1, 30))
def test_c_parser_fragmentation_at_every_hello_byte_and_coalesced_replies(device, cut):
    wire = encode_frame(Frame(Kind.HELLO, 1, struct.pack('<Q', 456)))
    cut = min(cut, len(wire)-1)
    assert exchange(device, wire[:cut]) == b''
    response = exchange(device, wire[cut:])
    frames = WireParser().feed(response+response)
    assert len(frames) == 2 and frames[0] == frames[1]
    assert struct.unpack_from('<QQ', frames[0].payload) == (123, 456)


@pytest.mark.parametrize('corruption', ('crc', 'magic', 'version', 'kind', 'length', 'reserved', 'sequence', 'cobs'))
def test_both_decoders_reject_corruption_and_resynchronize(device, corruption):
    good = encode_frame(Frame(Kind.HELLO, 1, struct.pack('<Q', 456)))
    raw = bytearray(cobs.decode(good[:-1]))
    offset = {'crc': -1, 'magic': 0, 'version': 2, 'kind': 3,
              'length': 4, 'reserved': 6, 'sequence': 8, 'cobs': 0}[corruption]
    raw[offset] ^= 0xff if corruption == 'kind' else 1
    if corruption not in ('crc', 'cobs'):
        raw[-4:] = struct.pack('<I', zlib.crc32(raw[:-4]))
    bad = cobs.encode(raw)+b'\0' if corruption != 'cobs' else b'\xff\1\0'
    parser = WireParser()
    assert parser.feed(bad) == () and parser.invalid_frames == 1
    assert exchange(device, bad) == b''
    for _ in range(8):
        assert parser.feed(b'X'*512) == ()
        assert exchange(device, b'X'*512) == b''
        assert len(parser.buffer) <= 253
    assert parser.feed(b'\0'+good)[0].kind == Kind.HELLO
    assert decode_frame(exchange(device, b'\0'+good)).kind == Kind.HELLO


def test_probe_never_executes_motion_or_clear_and_stop_is_idempotent(device):
    session = ready(device)
    for number, kind in enumerate((Kind.CONFIG, Kind.ARM_ZERO, Kind.GOAL, Kind.CLEAR_STOP), 3):
        response = decode_frame(exchange(device, encode_frame(Frame(kind, number, struct.pack('<QQ', 123, 456)))))
        assert struct.unpack('<QQQII', response.payload) == (123, 456, 1, 1, kind)
    wire = encode_frame(Frame(Kind.STOP, 7, struct.pack('<QQ', 123, 456)))
    first, duplicate = exchange(device, wire), exchange(device, wire)
    assert first == duplicate
    assert struct.unpack('<QQQII', decode_frame(first).payload) == (123, 456, 2, 0, Kind.STOP)
    feedback = telemetry(device)
    session.ingest(feedback, 1_002_100_000)
    assert session.feedback.state == 3 and session.feedback.fault == 1
    assert not session.feedback.flags & 16


def test_identity_reset_config_and_previous_connection_cannot_resume(device):
    session = ready(device)
    old = telemetry(device)
    wrong_session = old.payload[:8]+struct.pack('<Q', 999)+old.payload[16:]
    session.ingest(Frame(Kind.FEEDBACK, 1, wrong_session), 1_002_100_000)
    assert session.feedback is None
    reset = struct.pack('<Q', 124)+old.payload[8:]
    with pytest.raises(ProtocolFault, match='boot changed'):
        session.ingest(Frame(Kind.FEEDBACK, 1, reset), 1_002_200_000)
    with pytest.raises(ProtocolFault):
        session.sync_request(1_003_000_000)
    assert session.hello is None and session.fault
    with pytest.raises(ProtocolFault):
        session.latest(1_003_000_000)


@pytest.mark.parametrize('field', ('board', 'config', 'capability'))
def test_hello_must_confirm_exact_identity_config_and_motor_disabled(device, field):
    session = PicoProbeSession(BOARD, HASH, session_id=456)
    response = decode_frame(exchange(device, encode_frame(session.hello_request(1_000_000_000))))
    payload = bytearray(response.payload)
    payload[{'board': 16, 'config': 24, 'capability': 76}[field]] ^= 1
    with pytest.raises(ProtocolFault, match='mismatch'):
        session.ingest(Frame(Kind.HELLO, 1, bytes(payload)), 1_000_100_000)


def test_closed_measurement_time_never_refreshes_with_sync_receipt_or_duplicate(device):
    session = ready(device)
    frame = telemetry(device)
    session.ingest(frame, 1_002_100_000)
    closed = session.latest(1_002_100_000)
    assert closed is not None
    assert closed.earliest_capture_ns <= 1_002_000_000 <= closed.latest_capture_ns
    with pytest.raises(FrozenInstanceError):
        closed.receipt_ns = 9
    session.ingest(frame, 1_050_000_000)
    assert session.receipt_ns == 1_002_100_000
    request = session.sync_request(1_051_000_000)
    response = exchange(device, encode_frame(request), 5_051_050, 5_051_060)
    session.ingest(decode_frame(response), 1_051_150_000)
    assert session.latest(1_052_000_000) is closed
    assert session.latest(1_103_000_000) is None  # Expire even without another packet.
    session.ingest(telemetry(device, sequence=2), 1_202_100_000)
    assert session.latest(1_202_100_000) is None  # Same old MCU capture, new packet.
    session.ingest(telemetry(device, sequence=3, capture=5_203_000, healthy=False), 1_203_100_000)
    assert session.latest(1_203_100_000) is None


def test_regressing_measurement_and_delayed_pre_stop_epoch_fail_closed(device):
    session = ready(device)
    old = telemetry(device, sequence=2)
    request = session.stop_request(1_002_000_000)
    session.ingest(decode_frame(exchange(device, encode_frame(request))), 1_002_100_000)
    session.ingest(old, 1_002_200_000)
    assert session.feedback is None  # STOP ACK revokes even a first delayed frame.
    session.ingest(telemetry(device, sequence=3, capture=5_003_000), 1_003_100_000)
    with pytest.raises(ProtocolFault, match='regression'):
        session.ingest(telemetry(device, sequence=4, capture=5_002_000), 1_004_100_000)


def test_stop_ack_revokes_cached_old_epoch_and_has_separate_request_sequence(device):
    session = ready(device)
    session.ingest(telemetry(device, sequence=100), 1_002_100_000)
    assert session.latest(1_002_100_000) is not None
    request = session.stop_request(1_002_200_000)
    assert request.sequence < session.feedback.sequence  # Different sequence domains.
    session.ingest(decode_frame(exchange(device, encode_frame(request))), 1_002_300_000)
    assert session.pending_stop is None and session.stopped_epoch == 2
    assert session.latest(1_002_300_000) is None
    retry = session.stop_request(1_002_400_000)
    session.ingest(decode_frame(exchange(device, encode_frame(retry))), 1_002_500_000)
    assert session.pending_stop is None and session.stopped_epoch == 2
    session.ingest(telemetry(device, sequence=101, capture=5_003_000), 1_003_100_000)
    assert session.latest(1_003_100_000).feedback.arm_epoch == 2


def test_sync_response_must_match_pending_request_echo_and_session(device):
    session = ready(device)
    revision = session.clock.revision
    request = session.sync_request(1_003_000_000)
    response = decode_frame(exchange(device, encode_frame(request), 5_003_050, 5_003_060))
    session.ingest(Frame(Kind.TIME_SYNC, request.sequence-1, response.payload), 1_003_100_000)
    assert session.clock.revision == revision and session.pending_sync is not None
    bad_echo = response.payload[:16]+struct.pack('<Q', 1_002_000_000)+response.payload[24:]
    with pytest.raises(ProtocolFault, match='echo mismatch'):
        session.ingest(Frame(Kind.TIME_SYNC, request.sequence, bad_echo), 1_003_150_000)


def test_asymmetric_link_drift_and_deadline_against_independent_clock_oracle():
    clock = ClockInterval(drift_ppm=100)
    rng = random.Random(831)
    offset = 3_000_000_000
    mcu_ns = lambda host: host+offset+host*20//1_000_000
    for index in range(20):
        sent = 1_000_000_000+index*50_000_000
        outward, inward = rng.randrange(1000, 150000), rng.randrange(1000, 150000)
        processed = sent+outward+10_000
        received = processed+inward
        clock.observe(sent, mcu_ns(sent+outward)//1000, mcu_ns(processed)//1000, received)
        lo, hi = clock.bounds(received, now_ns=received)
        assert lo <= mcu_ns(received)-received <= hi
        deadline = received+90_000_000
        assert clock.deadline_us(deadline, now_ns=received) <= mcu_ns(deadline)//1000-1200
    with pytest.raises(MappingUnavailable, match='stale'):
        clock.bounds(received+1_000_000_001, now_ns=received+1_000_000_001)
    far_deadline = received+1_000_000_000_000
    assert clock.deadline_us(far_deadline, now_ns=received) <= mcu_ns(far_deadline)//1000-1200
    with pytest.raises(ProtocolFault, match='inconsistent'):
        clock.observe(received+1_000_000, 1_000_000_000_000, 1_000_000_000_001, received+1_100_000)
    assert clock.anchor_ns is None


@pytest.mark.parametrize('rate_ppm', (-100, 0, 100))
def test_long_transition_deadline_uses_conservative_endpoint_without_rejecting_short_lease(rate_ppm):
    clock = ClockInterval(drift_ppm=100)
    sent, received = 10_000_000_000, 10_001_280_000
    mcu = lambda ns: ns+3_000_000_000+ns*rate_ppm//1_000_000
    evaluated = sent+600_000
    clock.observe(sent, mcu(evaluated)//1000, mcu(evaluated)//1000, received)
    transition_end = received+6_400_000_000
    with pytest.raises(MappingUnavailable, match='uncertainty'):
        clock.bounds(transition_end, now_ns=received)
    assert clock.deadline_us(received+100_000_000, now_ns=received) > mcu(received)//1000
    assert clock.deadline_us(transition_end, now_ns=received) <= mcu(transition_end)//1000-1200


def test_closed_encoder_observation_survives_later_mapping_width_growth_until_original_expiry(device):
    session = ready(device)
    now = 1_002_100_000
    session.ingest(telemetry(device), now)
    observation = session.latest(now)
    assert observation is not None
    # A marginal later mapping is not permission to rewrite or revoke the
    # earlier capture interval. New deadlines still fail closed.
    session.clock.maximum_uncertainty_ns = 1
    assert session.latest(now+20_000_000) is observation
    with pytest.raises(MappingUnavailable, match='uncertainty'):
        session.clock.deadline_us(now+90_000_000, now_ns=now+20_000_000)
    assert session.latest(now+100_000_000) is None


@pytest.mark.parametrize('deadline', (True, 1.5, -1, 1 << 64))
def test_deadline_conversion_rejects_non_wire_timestamps(deadline):
    with pytest.raises(ValueError, match='host deadline'):
        ClockInterval().deadline_us(deadline, now_ns=0)


def test_mcu_clock_regression_is_not_hidden_by_roundtrip_uncertainty():
    clock = ClockInterval()
    clock.observe(1_000_000_000, 5_000_000, 5_000_001, 1_001_000_000)
    with pytest.raises(ProtocolFault, match='MCU clock regression'):
        clock.observe(1_001_000_000, 5_000_000, 5_000_001, 1_002_000_000)
    with pytest.raises(MappingUnavailable):
        clock.bounds(1_002_000_000, now_ns=1_002_000_000)


def test_fd_owner_fragmentation_backpressure_stop_and_eof(device):
    host, peer = socket.socketpair()
    host.setblocking(False); peer.setblocking(False)
    now = [1_000_000_000]
    owner = PicoProbeOwner(FdTransport(host.detach()), PicoProbeSession(BOARD, HASH, session_id=456),
                           monotonic_ns=lambda: now[0])
    try:
        for _ in range(20):
            owner.poll()
            try:
                data = peer.recv(512)
            except BlockingIOError:
                data = b''
            if data:
                response = exchange(device, data, (now[0]+4_000_000_000)//1000,
                                    (now[0]+4_000_000_000)//1000+1)
                if response:
                    peer.sendall(response)
            now[0] += 100_000
        assert owner.session.hello is not None and owner.session.clock.revision == 1
        peer.sendall(encode_frame(telemetry(device, capture=(now[0]+4_000_000_000)//1000)))
        for _ in range(3):
            owner.poll(); now[0] += 100_000
        assert owner.session.latest(now[0]) is not None
        owner.request_stop()
        owner.poll()
        request = WireParser().feed(peer.recv(512))
        assert request[-1].kind == Kind.STOP
        peer.sendall(exchange(device, encode_frame(request[-1])))
        owner.poll()
        assert owner.session.stopped_epoch == 2
        peer.close()
        with pytest.raises((OSError, ConnectionError)):
            owner.poll()
        assert owner.session.feedback is None
    finally:
        owner.close(); peer.close()


def test_no_progress_or_sequence_wrap_requires_explicit_new_owner():
    class Stalled:
        closed = False
        def write(self, data): return 0
        def read(self, size): return b''
        def close(self): self.closed = True
    now = [1_000_000_000]
    transport = Stalled()
    session = PicoProbeSession(BOARD, HASH, session_id=456)
    owner = PicoProbeOwner(transport, session, monotonic_ns=lambda: now[0])
    owner.poll()
    now[0] += 100_000_000
    with pytest.raises(ProtocolFault, match='backpressure'):
        owner.poll()
    assert transport.closed and session.hello is None
    session = PicoProbeSession(BOARD, HASH, session_id=456)
    session.sequence = (1 << 64)-1
    with pytest.raises(ProtocolFault, match='exhausted'):
        session.hello_request(0)


def test_trickling_tx_cannot_renew_first_attempt_timeout():
    class Trickle:
        closed = False
        def write(self, data): return 1
        def read(self, size): return b''
        def close(self): self.closed = True
    now = [1_000_000_000]
    transport = Trickle()
    owner = PicoProbeOwner(transport, PicoProbeSession(BOARD, HASH), monotonic_ns=lambda: now[0])
    for _ in range(10):
        owner.poll(); now[0] += 10_000_000
    with pytest.raises(ProtocolFault, match='backpressure'):
        owner.poll()
    assert transport.closed


def test_blocking_fd_is_rejected_before_ownership_transfer():
    stream, peer = socket.socketpair()
    try:
        with pytest.raises(ValueError, match='nonblocking'):
            FdTransport(stream.fileno())
    finally:
        stream.close(); peer.close()


def test_stop_preserves_partial_frame_and_precedes_next_status_request(device):
    now = [1_000_000_000]
    def clock():
        now[0] += 1000
        return now[0]
    class Chunked:
        def __init__(self):
            self.rx = bytearray()
            self.requests = []
            self.parser = WireParser()
        def write(self, data):
            part = data[:3]
            self.requests.extend(self.parser.feed(part))
            self.rx.extend(exchange(device, part, (now[0]+4_000_000_000)//1000,
                                    (now[0]+4_000_000_000)//1000+1))
            return len(part)
        def read(self, size):
            part = bytes(self.rx[:2]); del self.rx[:2]
            return part
        def close(self): pass
    transport = Chunked()
    owner = PicoProbeOwner(transport, PicoProbeSession(BOARD, HASH, session_id=456), monotonic_ns=clock)
    requested = False
    try:
        for _ in range(300):
            owner.poll(); now[0] += 100_000
            if owner.session.pending_sync is not None and owner._offset and not requested:
                owner.request_stop(); requested = True
            if owner.session.stopped_epoch:
                break
        assert requested and owner.session.stopped_epoch == 2
        assert [r.kind for r in transport.requests] == [Kind.HELLO, Kind.TIME_SYNC, Kind.STOP]
        assert not transport.parser.invalid_frames
    finally:
        owner.close()
