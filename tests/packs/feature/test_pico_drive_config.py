"""Resolver -> DRC1 -> actual C parser/control core. No device or motor I/O."""
from dataclasses import replace
import ctypes
import json
from pathlib import Path
import shutil
import struct
import subprocess
import pytest
from v3.adapters.pico_drive import Frame, Kind, ProtocolFault, decode_frame, encode_frame
from v3.adapters.pico_drive_config import ConfigTransfer, DriveConfigBlob, PicoTiming, drive_config
from v3.config import ConfigResolver

ROOT = Path(__file__).resolve().parents[3]
ACK = struct.Struct('<QQQIIIIIIQBBBB')


@pytest.fixture(scope='module')
def config():
    return drive_config(ConfigResolver.for_project(ROOT).resolve(), revision=7, timing=PicoTiming())


@pytest.fixture(scope='module')
def native(tmp_path_factory):
    cc = shutil.which('cc')
    if cc is None:
        pytest.skip('native compiler required')
    root = ROOT/'firmware/pico_drive'
    target = tmp_path_factory.mktemp('pico_control')/'fixture.so'
    subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wconversion', '-Wshadow',
        '-shared', '-fPIC', '-I', str(root/'include'), '-I', str(root/'vendor/cobs'),
        *(str(root/name) for name in ('src/drive_core.c', 'src/drive_protocol.c',
          'src/drive_control_protocol.c', 'src/drive_control_link.c', 'vendor/cobs/cobs.c', 'tests/control_fixture.c')),
        '-lm', '-o', str(target)], check=True, capture_output=True, text=True)
    lib = ctypes.CDLL(str(target))
    ptr, size, u64 = ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint64
    lib.r2_control_fixture_reset.argtypes = [ptr, size]
    lib.r2_control_fixture_reset.restype = ctypes.c_bool
    lib.r2_control_fixture_feed.argtypes = [ptr, size, u64, u64, ptr]
    lib.r2_control_fixture_feed.restype = size
    lib.r2_control_fixture_step.argtypes = [ctypes.c_uint32, ctypes.c_uint32, u64, ctypes.c_bool]
    lib.r2_control_fixture_feedback.argtypes = [ptr]
    lib.r2_control_fixture_feedback.restype = size
    lib.r2_control_fixture_output.argtypes = [ctypes.c_uint]
    lib.r2_control_fixture_output.restype = ctypes.c_double
    lib.r2_control_fixture_metadata.argtypes = [ctypes.c_uint]
    lib.r2_control_fixture_metadata.restype = ctypes.c_double
    lib.r2_control_fixture_epoch.argtypes = [u64]
    return lib


class Device:
    def __init__(self, lib, config):
        self.lib, self.config = lib, config
        assert lib.r2_control_fixture_reset(config.data, len(config.data))
        self.now, self.sequence, self.session, self.epoch = 1_000_000, 1, 456, 1
        hello = self.send(Kind.HELLO, struct.pack('<Q', self.session))
        assert struct.unpack_from('<I', hello.payload, 76)[0] == 6  # MODEL + GRAY, no motor

    def send(self, kind, payload, *, sequence=None, now=None, evaluation_delay=0):
        sequence = self.sequence if sequence is None else sequence
        self.sequence = max(self.sequence, sequence+1)
        self.now = self.now+100 if now is None else now
        wire, out = encode_frame(Frame(kind, sequence, payload)), ctypes.create_string_buffer(254)
        length = self.lib.r2_control_fixture_feed(wire, len(wire), self.now, self.now+evaluation_delay, out)
        self.now += evaluation_delay
        return decode_frame(out.raw[:length]) if length else None

    def prefix(self):
        return struct.pack('<QQQ', 123, self.session, self.epoch)

    def transfer(self, config=None):
        config = config or self.config
        transfer = ConfigTransfer(config, boot_id=123, session_id=self.session,
                                  arm_epoch=self.epoch, first_sequence=self.sequence)
        while not transfer.applied:
            q = transfer.request()
            transfer.accept(self.send(q.kind, q.payload, sequence=q.sequence))
        self.epoch = transfer.applied.arm_epoch
        return transfer.applied

    def step(self, left=0, right=0, *, healthy=True, advance=1000):
        self.now += advance
        self.lib.r2_control_fixture_step(left, right, self.now, healthy)

    def command(self, kind, *, left=200_000, right=200_000, issued=None, expires=None):
        issued = self.now if issued is None else issued
        expires = issued+20_000 if expires is None else expires
        payload = self.prefix()+struct.pack('<IIQQ', self.config.revision,
                  self.config.crc32, issued, expires)
        if kind == Kind.GOAL:
            payload += struct.pack('<ii', left, right)
        return self.send(kind, payload)

    def feedback(self):
        out = ctypes.create_string_buffer(254)
        length = self.lib.r2_control_fixture_feedback(out)
        return decode_frame(out.raw[:length])

    def status(self, reply):
        result = ACK.unpack(reply.payload)
        self.epoch = result[2]
        return result

    def stop(self):
        return self.status(self.send(Kind.STOP, self.prefix()[:16]))

    def confirm(self):
        return self.status(self.send(Kind.CONFIG, self.prefix()+struct.pack('<4I',
            4, self.config.revision, self.config.crc32, len(self.config.data))))


@pytest.fixture
def device(native, config):
    return Device(native, config)


def mutate(config, offset, fmt, value, *, revision=None):
    data = bytearray(config.data)
    struct.pack_into(fmt, data, offset, value)
    if revision is not None:
        struct.pack_into('<I', data, 4, revision)
    return DriveConfigBlob(config.revision if revision is None else revision, bytes(data))


def test_full_config_uses_resolver_and_generator_provenance(config, tmp_path):
    from tools.pico_drive_config import generate
    resolved = ConfigResolver.for_project(ROOT).resolve()
    control = resolved.runtime.composition.live_control.control
    encoder = resolved.runtime.sensor_inputs.inputs.encoder_backend
    limits = control.operational_constraints.wheel_limits
    pi = control.wheel_pi
    assert len(config.data) == 716
    assert struct.unpack_from('<3d', config.data, 16) == (
        control.chassis_control.track_width_m, encoder.left_step_distance_m, encoder.right_step_distance_m)
    assert struct.unpack_from('<7d', config.data, 40) == (
        pi.kp, pi.ki, pi.integrator_limit, pi.max_normalized_output,
        limits.maximum_mps, limits.minimum_mps, encoder.maximum_abs_velocity_mps)
    assert struct.unpack_from('<2i5I', config.data, 96) == (-1, 1, 100000, 3000, 150000, 1000, 2000)
    cursor = 124
    for curve in control.speed_map.curves:
        assert struct.unpack_from('<I', config.data, cursor)[0] == len(curve.points)+1
        cursor += 4
        assert struct.unpack_from('<dd',config.data,cursor)==(0.,min(curve.maintenance_output,curve.points[0].normalized_output))
        cursor += 16
        for point in curve.points:
            assert struct.unpack_from('<dd', config.data, cursor) == (point.speed_mps, point.normalized_output)
            cursor += 16
    generate(ROOT, tmp_path, drive_revision=7)
    manifest = json.loads((tmp_path/'pico_drive_config.json').read_text())
    assert (tmp_path/'pico_drive_config.bin').read_bytes() == config.data
    assert (manifest['crc32'], manifest['sha256']) == (config.crc32, config.sha256)
    assert manifest['motor_output_authority'] is False


def test_atomic_ack_requires_new_measurement_and_explicit_arm(device):
    device.step()
    applied = device.transfer()
    assert applied.revision == 7 and applied.arm_epoch == 2 and not applied.baseline_ready
    assert device.status(device.command(Kind.ARM_ZERO))[3] != 0
    device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.lib.r2_control_fixture_output(0) == 0
    sequence = device.sequence
    assert device.status(device.command(Kind.GOAL, right=-200_000))[3] == 0
    device.step()
    assert device.lib.r2_control_fixture_output(0) > 0
    assert device.lib.r2_control_fixture_output(1) < 0
    feedback = device.feedback()
    assert len(feedback.payload) == 156
    assert struct.unpack_from('<Q', feedback.payload, 24)[0] == sequence
    assert struct.unpack_from('<III', feedback.payload, 88) == (7, device.config.crc32, 716)
    assert struct.unpack_from('<I', feedback.payload, 80)[0] & 16 == 0


@pytest.mark.parametrize('speed', (.05, -.05, .005, -.005))
def test_zero_floor_real_c_core_preserves_low_target_feedforward_stop_and_lease(device, speed):
    from v3.config import ConfigResolver
    control = ConfigResolver.for_project(ROOT).resolve().runtime.composition.live_control.control
    device.step()
    device.transfer()
    device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    # No special transition permit: this is a steady positive/negative target.
    assert device.status(device.command(Kind.GOAL, left=round(speed*1e6), right=round(speed*1e6)))[3] == 0
    device.step()
    for side, index in (('left', 0), ('right', 1)):
        assert device.lib.r2_control_fixture_output(index) == pytest.approx(control.speed_map.lookup(side, speed)[0])
    device.stop()
    assert device.lib.r2_control_fixture_output(0) == device.lib.r2_control_fixture_output(1) == 0
    device.step()  # CLEAR requires fresh stopped acquisition, as in production.
    assert device.status(device.send(Kind.CLEAR_STOP, device.prefix()))[3] == 0
    device.confirm()
    device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.status(device.command(Kind.GOAL, left=round(speed*1e6), right=round(speed*1e6)))[3] == 0
    for _ in range(21):
        device.step()
    assert device.lib.r2_control_fixture_output(0) == device.lib.r2_control_fixture_output(1) == 0
    assert device.feedback().payload[85] == 2  # unchanged latched lease expiry


@pytest.mark.parametrize(('offset','fmt','value'), (
    (8,'I',32), (8,'I',0), (12,'I',0), (16,'d',float('nan')), (24,'d',float('inf')),
    (40,'d',float('nan')), (48,'d',-1), (64,'d',1.1), (72,'d',.7), (80,'d',.6),
    (88,'d',101), (96,'I',0), (104,'I',0), (108,'I',999), (112,'I',1),
    (116,'I',999), (120,'I',100001), (124,'I',33), (136,'d',.9), (152,'d',.01),
))
def test_bad_blob_with_valid_crc_cannot_modify_active_config(device, offset, fmt, value):
    device.transfer()
    old = device.feedback().payload[88:]
    with pytest.raises(ProtocolFault):
        device.transfer(mutate(device.config, offset, '<'+fmt, value, revision=8))
    assert device.feedback().payload[88:] == old
    assert device.lib.r2_control_fixture_output(0) == 0


@pytest.mark.parametrize(('offset','fmt','value'), ((24,'d',.0002), (96,'i',1), (8,'I',19)))
def test_host_cannot_reconfigure_running_encoder(device, offset, fmt, value):
    with pytest.raises(ProtocolFault):
        device.transfer(mutate(device.config, offset, '<'+fmt, value))
    assert device.feedback().payload[88:100] == bytes(12)


@pytest.mark.parametrize('failure', ('wrong_offset','duplicate_chunk','missing_chunk','wrong_crc','timeout','stop'))
def test_incomplete_or_invalid_transaction_never_applies(device, failure):
    t = ConfigTransfer(device.config, boot_id=123, session_id=456, arm_epoch=1, first_sequence=2)
    begin = t.request()
    if failure == 'wrong_crc':
        begin = replace(begin, payload=begin.payload[:40]+struct.pack('<I', device.config.crc32^1)+begin.payload[44:])
    t.accept(device.send(begin.kind, begin.payload, sequence=begin.sequence))
    q = t.request()
    if failure == 'wrong_offset': q = replace(q, payload=q.payload[:36]+struct.pack('<I',1)+q.payload[40:])
    if failure == 'missing_chunk': q = replace(q, payload=q.payload[:24]+struct.pack('<IQ',3,t.transfer_id))
    if failure == 'timeout': device.now += 1_000_000
    if failure == 'stop':
        device.stop()
        q = replace(q, sequence=device.sequence)
    response = device.send(q.kind, q.payload, sequence=q.sequence)
    if failure == 'duplicate_chunk':
        assert ACK.unpack(response.payload)[3] == 0
        response = device.send(q.kind, q.payload)
    if failure == 'wrong_crc':
        t.accept(response)
        with pytest.raises(ProtocolFault):
            while not t.applied:
                q = t.request(); t.accept(device.send(q.kind, q.payload, sequence=q.sequence))
    else:
        assert ACK.unpack(response.payload)[3] != 0
    assert device.feedback().payload[88:100] == bytes(12)


def test_stop_disconnect_confirm_preserve_config_but_never_rearm(device):
    device.transfer(); device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.status(device.command(Kind.GOAL))[3] == 0
    device.step()
    before = device.feedback().payload[88:]
    assert device.stop()[10:13] == (3, 1, 0)
    epoch = device.epoch
    assert device.stop()[2] == epoch
    device.lib.r2_control_fixture_disconnect()
    device.session = 789; device.sequence = 1
    device.send(Kind.HELLO, struct.pack('<Q', device.session)); device.step()
    assert device.status(device.send(Kind.CLEAR_STOP, device.prefix()))[3] == 0
    assert device.confirm()[3] == 0
    assert device.status(device.command(Kind.ARM_ZERO))[3] != 0
    device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.feedback().payload[88:] == before
    assert device.lib.r2_control_fixture_output(0) == 0


@pytest.mark.parametrize('traffic', ('sync','none','invalid','stale'))
def test_input_traffic_cannot_extend_original_lease(device,traffic):
    device.transfer(); device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    issued = device.now
    assert device.status(device.command(Kind.GOAL, issued=issued, expires=issued+5000))[3] == 0
    for _ in range(4):
        device.step()
        if traffic == 'sync': device.send(Kind.TIME_SYNC,device.prefix()[:16]+struct.pack('<Q',123))
        elif traffic == 'invalid':
            assert device.send(Kind.TIME_SYNC,struct.pack('<QQQ',999,456,123)) is None
        elif traffic == 'stale':
            assert device.send(Kind.TIME_SYNC,device.prefix()[:16]+struct.pack('<Q',123),sequence=1) is None
    device.step()
    assert device.feedback().payload[84:86] == bytes((3, 2))
    assert device.status(device.command(Kind.GOAL, expires=device.now+20000))[3] != 0
    assert device.lib.r2_control_fixture_output(0) == device.lib.r2_control_fixture_output(1) == 0


@pytest.mark.parametrize('kind', (Kind.ARM_ZERO, Kind.GOAL))
def test_delayed_or_future_command_cannot_create_new_deadline(device, kind):
    device.transfer(); device.step()
    if kind == Kind.GOAL: assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.status(device.command(kind, issued=device.now-20000, expires=device.now))[3] != 0
    assert device.status(device.command(kind, issued=device.now+10000))[3] != 0


def test_acquisition_fault_blocks_config_and_both_wheels(device):
    device.transfer(); device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.status(device.command(Kind.GOAL))[3] == 0
    device.step(healthy=False)
    assert device.feedback().payload[84:86] == bytes((3, 3))
    with pytest.raises(ProtocolFault): device.transfer()
    assert device.status(device.send(Kind.CLEAR_STOP, device.prefix()))[3] != 0
    assert device.lib.r2_control_fixture_output(0) == device.lib.r2_control_fixture_output(1) == 0


def test_reconfig_preserves_position_and_cannot_rollback_revision(device):
    device.transfer(); device.step(); device.step(0xffffffff,1); device.step(0xfffffffe,2)
    before = struct.unpack_from('<qq',device.feedback().payload,40)
    assert before == (2,2)
    device.transfer(mutate(device.config,40,'<d',.3,revision=8))
    assert struct.unpack_from('<qq',device.feedback().payload,40) == before
    assert device.feedback().payload[80] & 6 == 0
    with pytest.raises(ProtocolFault): device.transfer(device.config)
    assert struct.unpack_from('<I',device.feedback().payload,88)[0] == 8


def test_lost_ack_duplicate_apply_and_epoch_overflow(device):
    t = ConfigTransfer(device.config,boot_id=123,session_id=456,arm_epoch=1,first_sequence=2)
    while t.phase != 3:
        q=t.request(); t.accept(device.send(q.kind,q.payload,sequence=q.sequence))
    q=t.request(); response=device.send(q.kind,q.payload,sequence=q.sequence)
    assert ACK.unpack(response.payload)[2] == 2 and t.applied is None
    assert device.send(q.kind,q.payload,sequence=q.sequence) is None
    assert ACK.unpack(device.send(q.kind,q.payload).payload)[3] != 0
    t.abort('ACK timeout')
    with pytest.raises(ProtocolFault): t.accept(response)
    assert struct.unpack_from('<Q',device.feedback().payload,32)[0] == 2
    device.epoch=(1<<64)-1; device.lib.r2_control_fixture_epoch(device.epoch)
    with pytest.raises(ProtocolFault): device.transfer()
    assert device.status(device.command(Kind.ARM_ZERO))[3] != 0


@pytest.mark.parametrize('field', ('boot','session','sequence','epoch','revision','crc','length','ready','reserved'))
def test_wrong_applied_ack_is_terminal(device, field):
    t = ConfigTransfer(device.config,boot_id=123,session_id=456,arm_epoch=1,first_sequence=2)
    while t.phase != 3:
        q=t.request(); t.accept(device.send(q.kind,q.payload,sequence=q.sequence))
    q=t.request(); reply=device.send(q.kind,q.payload,sequence=q.sequence)
    if field == 'sequence': reply=replace(reply,sequence=reply.sequence+1)
    else:
        offsets={'boot':0,'session':8,'epoch':16,'revision':32,'crc':36,'length':40,'ready':58,'reserved':59}
        payload=bytearray(reply.payload); payload[offsets[field]] ^= 1
        reply=replace(reply,payload=bytes(payload))
    with pytest.raises(ProtocolFault): t.accept(reply)
    assert t.applied is None and t.fault


@pytest.mark.parametrize('timing', ({'maximum_lease_us':0},{'servo_period_us':True},
    {'maximum_sample_gap_us':500},{'missing_edge_us':1000},{'reversal_hold_us':100001}))
def test_timing_policy_is_explicit_and_consistent(timing):
    with pytest.raises(ValueError): PicoTiming(**timing)


@pytest.mark.parametrize('boundary', ('APPLY','CLEAR'))
@pytest.mark.parametrize('age', (0,1))
def test_sample_at_or_before_commit_cannot_become_new_baseline(device, boundary, age):
    device.transfer()
    if boundary == 'CLEAR':
        device.step(); device.stop(); device.step()
        assert device.status(device.send(Kind.CLEAR_STOP,device.prefix()))[3] == 0
    commit = device.now
    device.now = commit-age
    device.lib.r2_control_fixture_step(0,0,device.now,True)
    assert device.feedback().payload[84:86] == bytes((3,4))
    assert device.lib.r2_control_fixture_output(0) == 0


@pytest.mark.parametrize(('left','right'), ((200000,2147483647),(-2147483648,200000)))
def test_invalid_wheel_goal_never_partially_changes_pair(device,left,right):
    device.transfer(); device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    assert device.status(device.command(Kind.GOAL,left=left,right=right))[3] != 0
    assert device.feedback().payload[84:86] == bytes((3,6))
    assert device.lib.r2_control_fixture_output(0) == device.lib.r2_control_fixture_output(1) == 0


def test_maximum_supported_four_curve_blob_transfers_without_new_infrastructure(device):
    from v3.layers.l11_actuator_control import SpeedMapPoint
    resolved = ConfigResolver.for_project(ROOT).resolve()
    runtime = resolved.runtime
    composition = runtime.composition
    live = composition.live_control
    control = live.control
    curves = tuple(replace(curve,points=tuple(SpeedMapPoint(.02+(.582-.02)*i/30,
        .03+.61*i/30) for i in range(31))) for curve in control.speed_map.curves)
    updated = replace(resolved,runtime=replace(runtime,composition=replace(composition,
        live_control=replace(live,control=replace(control,speed_map=replace(control.speed_map,curves=curves))))))
    blob = drive_config(updated,revision=8,timing=PicoTiming())
    assert len(blob.data) == 2188
    assert device.transfer(blob).length == 2188


def test_native_feedforward_preserves_all_canonical_maintenance_curves_and_exact_zero(device):
    control=ConfigResolver.for_project(ROOT).resolve().runtime.composition.live_control.control
    curves={c.name:c for c in control.speed_map.curves}
    device.step(); device.transfer(); device.step()
    assert device.status(device.command(Kind.ARM_ZERO))[3]==0
    for speed in (1,10_000,20_000,80_000,200_000,-1,-10_000,-20_000,-80_000,-200_000,0):
        now=device.now+100
        payload=device.prefix()+struct.pack('<IIQQiiQ',device.config.revision,device.config.crc32,
            now,now+20_000,speed,speed,now+20_000)
        assert device.status(device.send(Kind.GOAL,payload,now=now))[3]==0
        for _ in range(3): device.step()  # Include the configured reversal hold.
        for i,side in enumerate(('left','right')):
            output=device.lib.r2_control_fixture_output(i)
            curve=curves[side+('_forward' if speed>=0 else '_reverse')]
            expected=0. if speed==0 else curve.interpolate(speed/1e6)*(1 if speed>0 else -1)
            assert output==pytest.approx(expected)


def test_maintenance_anchor_capacity_is_explicit_and_never_truncates_canonical_points():
    from v3.layers.l11_actuator_control import SpeedMapPoint
    resolved=ConfigResolver.for_project(ROOT).resolve()
    runtime=resolved.runtime
    composition=runtime.composition
    live=composition.live_control
    control=live.control
    curves=tuple(replace(curve,points=tuple(SpeedMapPoint(.02+(.582-.02)*i/31,
        .03+.61*i/31) for i in range(32))) for curve in control.speed_map.curves)
    updated=replace(resolved,runtime=replace(runtime,composition=replace(composition,
        live_control=replace(live,control=replace(control,speed_map=replace(control.speed_map,curves=curves))))))
    with pytest.raises(ValueError,match='maintenance anchor'):
        drive_config(updated,revision=8,timing=PicoTiming())


@pytest.mark.parametrize('change', ('trailing','truncated','revision_reuse'))
def test_noncanonical_or_revision_reused_blob_is_rejected(device,change):
    device.transfer()
    if change == 'revision_reuse': bad = mutate(device.config,40,'<d',.3)
    else: bad = DriveConfigBlob(8,struct.pack('<4sI',b'DRC1',8)+device.config.data[8:]+(b'\0' if change=='trailing' else b''))
    if change == 'truncated': bad = DriveConfigBlob(8,bad.data[:-1])
    with pytest.raises(ProtocolFault): device.transfer(bad)
    assert struct.unpack_from('<I',device.feedback().payload,88)[0] == 7


def test_wrong_identity_and_stale_sequence_cannot_advance_endpoint_clock(device):
    device.transfer(); device.step()
    now = device.now
    request = struct.pack('<QQQ',999,device.session,device.epoch)
    assert device.send(Kind.CLEAR_STOP,request,now=now+100000000) is None
    assert device.send(Kind.CLEAR_STOP,device.prefix(),sequence=1,now=now+100000000) is None
    device.now = now
    assert device.status(device.command(Kind.ARM_ZERO))[3] == 0


def test_critical_timing_fault_after_requested_stop_is_visible_and_needs_new_acquisition(device):
    device.transfer(); device.step(); device.stop()
    now = device.now
    assert device.send(Kind.TIME_SYNC,device.prefix()[:16]+struct.pack('<Q',123),now=now-1) is None
    assert device.feedback().payload[84:86] == bytes((3,4))
    assert device.status(device.send(Kind.CLEAR_STOP,device.prefix(),now=now+1))[3] != 0
    assert device.confirm()[3] != 0


def test_measurement_session_rejects_control_model_capability(device):
    from v3.adapters.pico_drive import PicoProbeSession
    session = PicoProbeSession(b'12345678',b'\1'+bytes(31),session_id=789)
    q = session.hello_request(1000000)
    device.lib.r2_control_fixture_disconnect()
    reply = device.send(q.kind,q.payload,sequence=q.sequence)
    with pytest.raises(ProtocolFault,match='capability'):
        session.ingest(reply,1000100)


def test_failed_candidate_cannot_change_applied_hardware_metadata(device):
    updated = mutate(device.config,12,'<I',16000,revision=8)
    device.transfer(updated)
    assert device.lib.r2_control_fixture_metadata(1) == 16000
    bad = mutate(updated,16,'<d',float('nan'),revision=9)
    with pytest.raises(ProtocolFault): device.transfer(bad)
    assert device.lib.r2_control_fixture_metadata(1) == 16000
    assert device.lib.r2_control_fixture_metadata(0) == .3557


@pytest.mark.parametrize('kind', (Kind.ARM_ZERO,Kind.GOAL))
def test_deadline_is_checked_at_evaluation_after_receive(device,kind):
    device.transfer(); device.step()
    if kind == Kind.GOAL: assert device.status(device.command(Kind.ARM_ZERO))[3] == 0
    issued = device.now
    payload = device.prefix()+struct.pack('<IIQQ',7,device.config.crc32,issued,issued+200)
    if kind == Kind.GOAL: payload += struct.pack('<ii',200000,200000)
    assert device.status(device.send(kind,payload,evaluation_delay=200))[3] != 0
    assert device.lib.r2_control_fixture_output(0) == device.lib.r2_control_fixture_output(1) == 0


def test_config_transfer_cannot_cross_timeout_between_receive_and_evaluation(device):
    t = ConfigTransfer(device.config,boot_id=123,session_id=456,arm_epoch=1,first_sequence=2)
    q = t.request(); t.accept(device.send(q.kind,q.payload,sequence=q.sequence))
    q = t.request()
    device.now += 999800
    reply = device.send(q.kind,q.payload,sequence=q.sequence,evaluation_delay=200)
    with pytest.raises(ProtocolFault): t.accept(reply)
    assert device.feedback().payload[88:100] == bytes(12)
