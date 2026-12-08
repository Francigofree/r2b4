"""Host lifecycle -> real C control/link codec. Entirely software, no devices."""
from dataclasses import replace
import ctypes
import struct

import pytest

from test_pico_drive_config import config, native  # shared compiled C endpoint fixture
from v3.adapters.pico_drive import (
    Frame, Kind, MappingUnavailable, ProtocolFault, WireParser, decode_frame, encode_frame,
)
from v3.adapters.pico_drive_control import PicoControlOwner, PicoControlSession


class Pair:
    def __init__(self, native, config):
        self.lib, self.config = native, config
        assert native.r2_control_fixture_reset(config.data, len(config.data))
        self.now = 1_000_000_000
        self.fb_sequence = 0
        self.session = PicoControlSession(b'12345678', b'\1'+bytes(31), session_id=456)
        self.exchange(self.session.hello_request(self.now))
        self.exchange(self.session.sync_request(self.now))
        self.step()

    def exchange(self, request):
        wire, out = encode_frame(request), ctypes.create_string_buffer(254)
        self.now += 10_000
        length = self.lib.r2_control_fixture_feed(wire, len(wire), self.now//1000, self.now//1000, out)
        assert length
        reply = decode_frame(out.raw[:length])
        self.now += 10_000
        self.session.ingest(reply, self.now)
        return reply

    def feedback(self):
        out = ctypes.create_string_buffer(254)
        length = self.lib.r2_control_fixture_feedback(out)
        self.fb_sequence += 1
        fb = replace(decode_frame(out.raw[:length]), sequence=self.fb_sequence)
        self.session.ingest(fb, self.now)
        return fb

    def step(self, *, healthy=True, advance=1_000_000):
        self.now += advance
        self.lib.r2_control_fixture_step(0, 0, self.now//1000, healthy)
        return self.feedback()

    def configure(self):
        while not self.session.config_confirmed:
            self.exchange(self.session.config_request(self.config, self.now))
        self.step()

    def timed(self, kind=Kind.ARM_ZERO, **kwargs):
        times = dict(issued_ns=self.now, expires_ns=self.now+50_000_000, now_ns=self.now)
        if kind == Kind.ARM_ZERO:
            return self.session.arm_request(**times, **kwargs)
        return self.session.goal_request(.2, -.2, **times, **kwargs)


@pytest.fixture
def pair(native, config):
    return Pair(native, config)


def test_resolved_config_original_lease_stop_clear_confirm_and_new_baseline(pair):
    p, s = pair, pair.session
    p.configure()
    p.exchange(p.timed())
    goal = p.timed(Kind.GOAL)
    p.exchange(goal)
    p.step()
    assert p.lib.r2_control_fixture_output(0) > 0
    assert p.lib.r2_control_fixture_output(1) < 0
    assert s.latest(p.now).feedback.applied_sequence == goal.sequence
    assert s.latest(p.now).feedback.flags & 16 == 0
    p.exchange(s.stop_request(p.now))
    assert not s.config_confirmed and s.state == 3
    assert p.lib.r2_control_fixture_output(0) == p.lib.r2_control_fixture_output(1) == 0
    p.step()
    p.exchange(s.clear_request(p.now))
    p.exchange(s.confirm_request(p.config, p.now))
    with pytest.raises(ProtocolFault, match='baseline'):
        p.timed()
    p.step()
    p.exchange(p.timed())
    assert p.lib.r2_control_fixture_output(0) == p.lib.r2_control_fixture_output(1) == 0


def test_model_continues_safety_without_host_requests_and_never_rearms(pair):
    p, s = pair, pair.session
    p.configure(); p.exchange(p.timed()); p.exchange(p.timed(Kind.GOAL))
    for _ in range(51):
        p.step()
    assert s.state == 3 and s.device_fault == 2 and not s.config_confirmed
    assert p.lib.r2_control_fixture_output(0) == p.lib.r2_control_fixture_output(1) == 0
    with pytest.raises(ProtocolFault):
        p.timed(Kind.GOAL)
    # Latched lease fault and healthy acquisition are independent evidence.
    assert s.latest(p.now).feedback.flags & 1
    p.exchange(s.clear_request(p.now))
    assert s.state == 0 and not s.config_confirmed


def test_manual_wheel_reversals_keep_measurement_alive_without_motor_permission(pair):
    p, s = pair, pair.session
    for stopped in (False, True):
        if stopped:
            p.exchange(s.stop_request(p.now))
        baseline = s.feedback.left_count
        for raw in (1, 2, 1, 0, (1 << 32)-1, 0):
            p.now += 1_000_000
            p.lib.r2_control_fixture_step(raw, 0, p.now//1000, True)
            p.feedback()
            assert s.latest_measurement(p.now) is not None
            assert s.feedback.flags & 1
            assert s.state == (3 if stopped else 0)
            assert s.device_fault == (1 if stopped else 0)
            assert p.lib.r2_control_fixture_output(0) == p.lib.r2_control_fixture_output(1) == 0
        assert s.feedback.left_count == baseline


def test_acquisition_subcause_survives_wire_without_making_bad_measurement_healthy(pair):
    p, s = pair, pair.session
    packet = p.step(healthy=False)
    assert s.device_fault == 3 and not s.feedback.flags & 1
    assert s.feedback.acquisition_fault_detail == 256
    assert s.latest_measurement(p.now) is None
    # Existing motor images without the passive extension remain readable.
    s.ingest(replace(packet, sequence=packet.sequence+1, payload=packet.payload[:156]), p.now)
    assert s.feedback.acquisition_fault_detail == 0
    assert s.latest_measurement(p.now) is None


@pytest.mark.parametrize('bad', ('healthy_state', 'unknown_bit', 'zero_detail'))
def test_invalid_acquisition_diagnostic_extension_is_fail_closed(pair, bad):
    p, s = pair, pair.session
    packet = p.step(healthy=bad == 'healthy_state')
    detail = 512 if bad == 'unknown_bit' else 0 if bad == 'zero_detail' else 1
    data = packet.payload[:156] + struct.pack('<I', detail)
    with pytest.raises(ProtocolFault, match='acquisition fault detail'):
        s.ingest(replace(packet, sequence=packet.sequence+1, payload=data), p.now)


@pytest.mark.parametrize('bad', ('expired', 'future', 'too_long', 'mapping_stale'))
def test_original_deadline_is_never_recreated_at_send_time(pair, bad):
    p, s = pair, pair.session
    p.configure()
    issued, expires = p.now, p.now+50_000_000
    if bad == 'expired': issued, expires = p.now-60_000_000, p.now-10_000_000
    elif bad == 'future': issued += 100_000
    elif bad == 'too_long': expires += 100_000_000
    else: s.clock.maximum_age_ns = 1
    with pytest.raises((MappingUnavailable, ProtocolFault)):
        s.arm_request(issued_ns=issued, expires_ns=expires, now_ns=p.now)
    assert s.pending is None
    assert p.lib.r2_control_fixture_output(0) == 0


def test_serialized_goal_deadline_is_frozen_and_earlier_than_original_expiry(pair):
    p, s = pair, pair.session
    p.configure(); p.exchange(p.timed())
    goal = p.timed(Kind.GOAL)
    issued, expires = struct.unpack_from('<QQ', goal.payload, 32)
    original_payload = goal.payload
    assert expires*1000 < p.now+50_000_000
    assert expires-issued <= 100_000
    # A later TIME_SYNC cannot mutate a previously serialized goal.
    s.clock.observe(p.now, p.now//1000, p.now//1000, p.now+1000)
    assert goal.payload == original_payload


@pytest.mark.parametrize('field', ('boot', 'session', 'epoch', 'revision', 'crc', 'state', 'reserved', 'result'))
def test_correlated_invalid_ack_never_grants_arm(pair, field):
    p, s = pair, pair.session
    p.configure()
    request = p.timed()
    wire, out = encode_frame(request), ctypes.create_string_buffer(254)
    length = p.lib.r2_control_fixture_feed(wire,len(wire),p.now//1000,p.now//1000,out)
    reply = decode_frame(out.raw[:length])
    data = bytearray(reply.payload)
    offset = {'boot':0,'session':8,'epoch':16,'revision':32,'crc':36,'state':56,'reserved':59,'result':24}[field]
    data[offset] ^= 1
    reply = replace(reply, payload=bytes(data))
    if field == 'session':
        s.ingest(reply, p.now)  # A previous connection's ACK cannot complete this request.
        with pytest.raises(ProtocolFault, match='response timeout'):
            s.check_timeout(p.now+500_000_000)
    else:
        with pytest.raises(ProtocolFault):
            s.ingest(reply, p.now)
    assert s.fault and not s.config_confirmed


def test_stop_supersedes_config_and_ignores_late_apply_ack(pair):
    p, s = pair, pair.session
    while s.transfer is None or s.transfer.phase != 3:
        p.exchange(s.config_request(p.config,p.now))
    apply = s.config_request(p.config,p.now)
    out, wire = ctypes.create_string_buffer(254), encode_frame(apply)
    length = p.lib.r2_control_fixture_feed(wire,len(wire),p.now//1000,p.now//1000,out)
    late = decode_frame(out.raw[:length])
    p.exchange(s.stop_request(p.now))
    epoch = s.epoch
    s.ingest(late, p.now)
    assert s.epoch == epoch and s.state == 3 and not s.config_confirmed
    p.step()
    p.exchange(s.clear_request(p.now)); p.exchange(s.confirm_request(p.config,p.now)); p.step()
    p.exchange(p.timed())
    assert s.state == 1


def test_prior_epoch_feedback_and_duplicate_cannot_revive_observation(pair):
    p, s = pair, pair.session
    p.configure(); old = p.step()
    p.exchange(s.stop_request(p.now))
    assert s.latest(p.now) is None
    s.ingest(replace(old,sequence=old.sequence+100),p.now)
    assert s.latest(p.now) is None and not s.config_confirmed
    p.step()
    current = s.observation
    s.ingest(old,p.now)
    assert s.observation == current


@pytest.mark.parametrize('change', ('motor', 'length', 'boot', 'capture', 'config', 'sequence'))
def test_bad_feedback_is_fail_closed(pair, change):
    p, s = pair, pair.session
    p.configure(); p.exchange(p.timed()); p.exchange(p.timed(Kind.GOAL)); fb = p.step()
    data = bytearray(fb.payload)
    if change == 'motor': data[80] |= 16
    elif change == 'length': data.pop()
    elif change == 'boot': data[0] ^= 1
    elif change == 'capture': struct.pack_into('<Q',data,16,1)
    elif change == 'config': data[92] ^= 1
    elif change == 'sequence': struct.pack_into('<Q',data,24,s.sequence+100)
    with pytest.raises(ProtocolFault):
        s.ingest(replace(fb,sequence=fb.sequence+1,payload=bytes(data)),p.now)
    assert s.fault
    assert not s.config_confirmed and s.observation is None


def test_transfer_total_deadline_cannot_be_extended_by_acks(pair):
    p, s = pair, pair.session
    p.exchange(s.config_request(p.config,p.now))
    start = s._transfer_since_ns
    p.now += 400_000_000
    p.exchange(s.config_request(p.config,p.now))
    p.now += 400_000_000
    p.exchange(s.config_request(p.config,p.now))
    with pytest.raises(ProtocolFault,match='total'):
        s.check_timeout(start+1_000_000_000)
    assert s.fault and not s.config_confirmed


@pytest.mark.parametrize('kind', (Kind.ARM_ZERO,Kind.GOAL))
def test_ack_after_original_expiry_cannot_restore_active_state(pair, kind):
    p, s = pair, pair.session
    p.configure()
    if kind == Kind.GOAL:
        p.exchange(p.timed())
    q = p.timed(kind)
    out, wire = ctypes.create_string_buffer(254), encode_frame(q)
    length = p.lib.r2_control_fixture_feed(wire,len(wire),p.now//1000,p.now//1000,out)
    reply = decode_frame(out.raw[:length])
    original = s.latest_measurement(p.now)
    s.ingest(reply,p.now+50_000_000)
    assert not s.fault and not s.config_confirmed
    assert s.pending.frame.kind == Kind.STOP
    assert s.latest_measurement(p.now+50_000_000) is original
    # The superseded ACK cannot restore ARM/GOAL authority, even if repeated.
    s.ingest(reply,p.now+50_000_001)
    assert s.pending.frame.kind == Kind.STOP


@pytest.mark.parametrize('expiry_observed', (False, True))
def test_mcu_previous_lease_expiring_in_flight_revokes_goal_without_losing_encoder(pair,expiry_observed):
    p,s=pair,pair.session
    p.configure()
    p.exchange(p.timed())
    goal=s.goal_request(.2,.2,issued_ns=p.now,expires_ns=p.now+100_000_000,now_ns=p.now)
    # Expiry either precedes dispatch (INVALID epoch), or is detected during
    # goal acceptance (STATE). Neither rejection is a session/sensor failure.
    if expiry_observed:
        for _ in range(60): p.step()
    else:
        p.now+=60_000_000
    original=s.latest_measurement(p.now)
    p.exchange(goal)
    assert not s.fault and not s.config_confirmed
    assert s.pending.frame.kind==Kind.STOP
    assert s.latest_measurement(p.now) is original
    p.exchange(s.pending.frame)
    p.step()
    assert s.state==3 and s.device_fault==2
    assert s.latest_measurement(p.now).feedback.capture_us>original.feedback.capture_us
    p.exchange(s.clear_request(p.now))
    p.exchange(s.confirm_request(p.config,p.now))
    p.step()
    p.exchange(p.timed())
    p.exchange(p.timed(Kind.GOAL))
    p.step()
    assert s.state==2 and not s.fault


def test_cached_observation_expires_with_original_lease_without_feedback(pair):
    p, s = pair, pair.session
    p.configure(); p.exchange(p.timed()); p.exchange(p.timed(Kind.GOAL))
    p.step()
    assert s.latest(p.now) is not None
    assert s.latest(s._lease_expires_ns) is None


def test_new_epoch_feedback_before_apply_ack_does_not_double_increment_epoch(pair):
    p, s = pair, pair.session
    while s.transfer is None or s.transfer.phase != 3:
        p.exchange(s.config_request(p.config,p.now))
    q = s.config_request(p.config,p.now)
    out, wire = ctypes.create_string_buffer(254), encode_frame(q)
    length = p.lib.r2_control_fixture_feed(wire,len(wire),p.now//1000,p.now//1000,out)
    reply = decode_frame(out.raw[:length])
    p.step()
    s.ingest(reply,p.now)
    assert s.epoch == 2 and s.config_confirmed
    with pytest.raises(ProtocolFault,match='baseline'):
        p.timed()
    p.step(); p.exchange(p.timed())


class Stream:
    """Nonblocking byte transport through the exact C link used by USB."""
    def __init__(self, pair, *, write_limit=64):
        self.pair = pair
        self.write_limit = write_limit
        self.closed = False
        self.read_limit = 64
        self.writes = []
        lib = pair.lib
        ptr, size, u64 = ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint64
        lib.r2_control_fixture_link_feed.argtypes = [ptr,size,u64,u64]
        lib.r2_control_fixture_link_feed.restype = ctypes.c_bool
        lib.r2_control_fixture_link_tx.argtypes = [ptr]
        lib.r2_control_fixture_link_tx.restype = size
        lib.r2_control_fixture_link_publish.argtypes = [u64,u64]
        lib.r2_control_fixture_link_connect.argtypes = [ctypes.c_bool]

    def write(self, data):
        assert len(data) <= 64
        part = data[:self.write_limit]
        self.writes.append(part)
        assert self.pair.lib.r2_control_fixture_link_feed(part,len(part),self.pair.now//1000,self.pair.now//1000)
        return len(part)

    def read(self, size):
        assert size <= 64
        if self.read_limit == 0:
            return b''
        out = ctypes.create_string_buffer(64)
        length = self.pair.lib.r2_control_fixture_link_tx(out)
        return out.raw[:length]

    def close(self):
        self.closed = True


def make_owner(pair, *, write_limit=64):
    # Reset model and session; the owner performs HELLO itself.
    assert pair.lib.r2_control_fixture_reset(pair.config.data,len(pair.config.data))
    pair.session = PicoControlSession(b'12345678',b'\1'+bytes(31),session_id=789)
    stream = Stream(pair,write_limit=write_limit)
    owner = PicoControlOwner(stream,pair.session,monotonic_ns=lambda: pair.now)
    return owner,stream


def poll_until(pair, owner, predicate, maximum=100):
    for _ in range(maximum):
        pair.now += 100_000
        owner.poll()
        if predicate():
            return
    pytest.fail('bounded software exchange did not complete')


def test_bounded_owner_full_config_and_stop_over_actual_c_link(pair):
    p = pair
    owner, stream = make_owner(p,write_limit=7)
    s = p.session
    poll_until(p,owner,lambda: s.clock.revision > 0)
    p.step()
    while not s.config_confirmed:
        s.config_request(p.config,p.now)
        poll_until(p,owner,lambda: s.pending is None)
    p.step()
    s.arm_request(issued_ns=p.now,expires_ns=p.now+50_000_000,now_ns=p.now)
    poll_until(p,owner,lambda: s.pending is None)
    owner.request_stop()
    poll_until(p,owner,lambda: s.state == 3)
    assert not s.config_confirmed and s.device_fault == 1
    assert not stream.closed
    owner.close()
    assert stream.closed and s.observation is None


@pytest.mark.parametrize('partial', (False,True))
@pytest.mark.parametrize('via_owner', (False,True))
def test_stop_preempts_unsent_or_partial_config_and_no_request_retries(pair, partial, via_owner):
    p = pair
    owner, stream = make_owner(p,write_limit=64)
    s = p.session
    poll_until(p,owner,lambda: s.clock.revision > 0)
    p.step()
    s.config_request(p.config,p.now)
    stream.write_limit = 5 if partial else 0
    owner.poll()
    if via_owner: owner.request_stop()
    else: s.stop_request(p.now)
    stream.write_limit = 64
    poll_until(p,owner,lambda: s.state == 3 and s.pending is None)
    assert not s.config_confirmed
    parser, sent = WireParser(), []
    for part in stream.writes:
        assert len(part) <= 64
        sent.extend(parser.feed(part))
    assert [f.kind for f in sent] == [Kind.HELLO,Kind.TIME_SYNC]+([Kind.CONFIG] if partial else [])+[Kind.STOP]
    assert len({f.sequence for f in sent}) == len(sent)
    assert p.lib.r2_control_fixture_output(0) == 0


def test_link_finishes_partial_telemetry_then_sends_stop_ack_before_new_telemetry(pair):
    p, s = pair, pair.session
    stream = Stream(p)
    p.lib.r2_control_fixture_link_publish(10,p.now//1000)
    parser = WireParser()
    assert parser.feed(stream.read(64)) == ()  # Partial 122-byte feedback frame.
    stop = s.stop_request(p.now)
    stream.write(encode_frame(stop))
    frames = []
    for _ in range(5):
        p.lib.r2_control_fixture_link_publish(11,p.now//1000+20000)
        frames.extend(parser.feed(stream.read(64)))
    assert [f.kind for f in frames[:2]] == [Kind.FEEDBACK,Kind.ACK]
    s.ingest(frames[1],p.now)
    assert s.state == 3 and not s.config_confirmed


def test_link_disconnect_clears_partial_data_and_requires_explicit_new_session(pair):
    p, s = pair, pair.session
    stream = Stream(p)
    stream.write(encode_frame(s.sync_request(p.now))[:5])
    p.lib.r2_control_fixture_link_connect(False)
    p.lib.r2_control_fixture_link_connect(True)
    other = PicoControlSession(b'12345678',b'\1'+bytes(31),session_id=789)
    stream.write(encode_frame(other.hello_request(p.now)))
    parser = WireParser()
    frames = parser.feed(stream.read(64))+parser.feed(stream.read(64))
    assert frames[0].kind == Kind.HELLO
    other.ingest(frames[0],p.now)
    p.session = other
    p.feedback()
    assert other.state == 3 and not other.config_confirmed


@pytest.mark.parametrize('failure', ('tx', 'ack', 'eof'))
def test_owner_failure_closes_transport_without_reconnect_or_rearm(pair, failure):
    p = pair
    owner, stream = make_owner(p)
    s = p.session
    poll_until(p,owner,lambda: s.clock.revision > 0)
    p.step()
    s.config_request(p.config,p.now)
    if failure == 'tx':
        stream.write_limit = 0
        owner.poll(); p.now += 100_000_000
    elif failure == 'ack':
        stream.read_limit = 0
        owner.poll(); p.now += 500_000_000
    else:
        def eof(size): raise ConnectionError('EOF')
        stream.read = eof
    with pytest.raises((ProtocolFault,ConnectionError)):
        owner.poll()
    assert stream.closed and not s.config_confirmed and s.observation is None
    with pytest.raises(ProtocolFault,match='closed'):
        owner.poll()


def test_new_unmapped_feedback_keeps_original_qualified_snapshot_only_until_its_deadline(pair):
    p, s = pair, pair.session
    p.configure()
    known = s.latest(p.now)
    assert known is not None and known.config_confirmed
    maximum = s.clock.maximum_uncertainty_ns
    s.clock.maximum_uncertainty_ns = 1  # The next sample cannot be qualified.
    p.step()  # Keep the actual C acquisition within its configured 3 ms bound.
    assert s.feedback.sequence > known.feedback.sequence
    assert s.latest(p.now) is known
    for _ in range(100):
        p.step()
    assert s.latest(p.now) is None  # New RX never renews original measurement age.
    s.clock.maximum_uncertainty_ns = maximum
    p.step()
    assert s.latest(p.now).earliest_capture_ns > known.earliest_capture_ns


def test_repeated_pending_stop_preserves_only_read_only_stopped_encoder_evidence(pair):
    p, s = pair, pair.session
    p.configure()
    p.exchange(s.stop_request(p.now))
    p.step()
    known = s.latest(p.now)
    assert known is not None and known.feedback.state == 3
    repeated = s.stop_request(p.now)
    assert s.latest(p.now) is known
    assert not known.config_confirmed and not known.post_commit_baseline
    assert known.feedback.left_output_ppm == known.feedback.right_output_ppm == 0
    p.exchange(repeated)
    assert s.latest(p.now) is known
    s.stop_request(p.now)
    p.now = known.earliest_capture_ns+100_000_001
    assert s.latest(p.now) is None  # Repeated STOP cannot renew capture freshness.


@pytest.mark.parametrize('armed', (False,True))
def test_first_pending_stop_never_preserves_disarmed_or_armed_authority(pair,armed):
    p, s = pair, pair.session
    p.configure()
    if armed:
        p.exchange(p.timed())
        p.step()
    assert s.latest(p.now) is not None
    s.stop_request(p.now)
    assert s.latest(p.now) is None and not s.config_confirmed


@pytest.mark.parametrize('restriction', ('fault', 'stop', 'config_revoked'))
def test_unmapped_restrictive_feedback_cannot_reuse_old_qualified_snapshot(pair, restriction):
    p, s = pair, pair.session
    p.configure()
    known = s.latest(p.now)
    s.clock.maximum_uncertainty_ns = 1
    if restriction == 'stop':
        p.exchange(s.stop_request(p.now))
        p.step()
    elif restriction == 'fault':
        p.step(healthy=False)
    else:
        s.config_confirmed = False
        p.step()
    assert known is not None and s.observation is None
    assert s.latest(p.now) is None


def test_cleanup_failure_cannot_mask_original_transport_exception(pair):
    p = pair
    owner, stream = make_owner(p)
    poll_until(p,owner,lambda:p.session.hello is not None)
    def eof(_size):
        raise ConnectionError('original EOF')
    def failing_close():
        stream.closed = True
        raise OSError('cleanup close failed')
    stream.read, stream.close = eof, failing_close
    with pytest.raises(ConnectionError,match='original EOF'):
        owner.poll()
    assert stream.closed


def test_shutdown_sequence_exhaustion_closes_without_reusing_a_request_identity(pair):
    p = pair
    owner, stream = make_owner(p)
    poll_until(p,owner,lambda:p.session.hello is not None)
    p.session.sequence = (1 << 64)-1
    writes = len(stream.writes)
    assert not owner.stop_and_close(timeout_s=.02,poll_interval_s=.0001)
    assert stream.closed and len(stream.writes) == writes


@pytest.mark.parametrize('bad', ('boot','session','epoch','state','fault','request_kind'))
def test_shutdown_never_claims_an_unrelated_or_invalid_stop_ack(pair,bad):
    from types import SimpleNamespace
    p = pair
    owner, stream = make_owner(p)
    poll_until(p,owner,lambda:p.session.hello is not None)
    parser = owner.parser
    def tampered(data):
        frames = []
        for frame in parser.feed(data):
            if frame.kind == Kind.ACK:
                payload = bytearray(frame.payload)
                if bad in ('boot','session','epoch'):
                    struct.pack_into('<Q',payload,{'boot':0,'session':8,'epoch':16}[bad],0)
                elif bad == 'request_kind':
                    struct.pack_into('<I',payload,28,Kind.GOAL)
                else:
                    payload[56 if bad == 'state' else 57] = 0
                frame = replace(frame,payload=bytes(payload))
            frames.append(frame)
        return frames
    owner.parser = SimpleNamespace(feed=tampered)
    assert not owner.stop_and_close(timeout_s=.02,poll_interval_s=.0001)
    assert stream.closed


def test_link_coalesces_multiple_stop_acknowledgments_but_never_releases_latch(pair):
    p, s = pair, pair.session
    stream = Stream(p)
    p.lib.r2_control_fixture_link_publish(10,p.now//1000)
    parser = WireParser()
    parser.feed(stream.read(64))
    first = s.stop_request(p.now)
    stream.write(encode_frame(first))
    epoch = struct.unpack_from('<Q',p.feedback().payload,32)[0]
    stream.write(encode_frame(replace(first,sequence=first.sequence+1)))
    frames = []
    for _ in range(4): frames.extend(parser.feed(stream.read(64)))
    assert [f.kind for f in frames] == [Kind.FEEDBACK,Kind.ACK]
    assert frames[-1].sequence == first.sequence+1
    assert struct.unpack_from('<Q',frames[-1].payload,16)[0] == epoch
    assert p.lib.r2_control_fixture_output(0) == p.lib.r2_control_fixture_output(1) == 0


@pytest.mark.parametrize('capabilities', (1,2,7,14))
def test_control_session_requires_exact_motor_disabled_model_capability(capabilities):
    s = PicoControlSession(b'12345678',b'\1'+bytes(31),session_id=456)
    q = s.hello_request(1_000_000)
    payload = struct.pack('<QQ8s32sQQII',123,456,b'12345678',b'\1'+bytes(31),1,1,1,capabilities)
    with pytest.raises(ProtocolFault,match='capability'):
        s.ingest(Frame(Kind.HELLO,q.sequence,payload),1_001_000)
    assert s.hello is None and s.fault


def test_stop_tolerates_partial_pre_stop_active_telemetry_before_its_ack(pair):
    p, s = pair, pair.session
    p.configure(); p.exchange(p.timed()); p.exchange(p.timed(Kind.GOAL)); p.step()
    stream, parser = Stream(p), WireParser()
    p.lib.r2_control_fixture_link_publish(10,p.now//1000)
    assert parser.feed(stream.read(64)) == ()
    stream.write(encode_frame(s.stop_request(p.now)))
    frames = []
    for _ in range(4): frames.extend(parser.feed(stream.read(64)))
    assert [f.kind for f in frames] == [Kind.FEEDBACK,Kind.ACK]
    assert frames[0].payload[84] == 2  # A genuine pre-STOP ACTIVE snapshot.
    s.ingest(frames[0],p.now)
    assert not s.fault and s.observation is None
    s.ingest(frames[1],p.now)
    s.ingest(replace(frames[0],sequence=11),p.now)  # Old epoch after ACK too.
    assert not s.fault and s.state == 3 and not s.config_confirmed


def test_arm_feedback_before_ack_cannot_skip_ack_correlation(pair):
    p, s = pair, pair.session
    p.configure()
    q = p.timed()
    out, wire = ctypes.create_string_buffer(254), encode_frame(q)
    length = p.lib.r2_control_fixture_feed(wire,len(wire),p.now//1000,p.now//1000,out)
    reply = decode_frame(out.raw[:length])
    p.step()
    assert s.pending is not None
    with pytest.raises(ProtocolFault,match='pending'):
        p.timed(Kind.GOAL)
    s.ingest(reply,p.now)
    assert s.state == 1 and s.pending is None and not s.fault
