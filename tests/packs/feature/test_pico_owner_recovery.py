"""Clean-owner restart and closed MCU permits over the real C motor model.

No device is opened: both stream and spawned-process transports are memory.
"""
import ctypes
from dataclasses import replace
import time

import pytest

from test_pico_drive_control import Pair, Stream
from test_pico_provider_runtime import (
    MemoryMotorTransport, config, motor_library, pico_documents, wait_for,
)
from v3.adapters.pico_drive import Kind, ProtocolFault, WireParser, decode_frame, encode_frame
from v3.adapters.pico_drive_config import drive_config
from v3.adapters.pico_drive_control import PicoControlOwner
from v3.adapters.pico_drive_process import PicoDriveProcess, PicoFinalPump, PicoMotorSession
from v3.config import ConfigResolver
from v3.contracts import (
    FinalActuation, McuActuatorPermit, MotionValidity, SafetyDecision, TickContext, WheelServoTarget,
)
from v3.pico_config import encoder_identity


def motor_api(library):
    lib=ctypes.CDLL(library)
    ptr,size,u64=ctypes.c_void_p,ctypes.c_size_t,ctypes.c_uint64
    signatures={
        'reset':([ptr,size],ctypes.c_bool),
        'identity':([ptr,ptr],ctypes.c_bool),
        'motor':([ctypes.c_bool],ctypes.c_bool),
        'feed':([ptr,size,u64,u64,ptr],size),
        'step':([ctypes.c_uint32,ctypes.c_uint32,u64,ctypes.c_bool],None),
        'feedback':([ptr],size),
        'applied':([ctypes.c_uint],ctypes.c_double),
        'disconnect':([],None),
        'link_feed':([ptr,size,u64,u64],ctypes.c_bool),
        'link_tx':([ptr],size),
        'link_publish':([u64,u64],None),
        'link_connect':([ctypes.c_bool],None),
    }
    for name,(arguments,result) in signatures.items():
        function=getattr(lib,'r2_control_fixture_'+name)
        function.argtypes,function.restype=arguments,result
    return lib


class MotorPair(Pair):
    def __init__(self,library,blob,identity=b'\1'+bytes(31),*,realtime=False):
        self.lib,self.config=motor_api(library),blob
        self.realtime=realtime
        assert self.lib.r2_control_fixture_reset(blob.data,len(blob.data))
        assert self.lib.r2_control_fixture_identity(b'12345678',identity)
        assert self.lib.r2_control_fixture_motor(True)
        self.now=time.monotonic_ns() if realtime else 1_000_000_000
        self.fb_sequence=0
        self.session=PicoMotorSession(b'12345678',identity,session_id=456)
        self.exchange(self.session.hello_request(self.now))
        self.exchange(self.session.sync_request(self.now))
        self.step()

    def exchange(self,request):
        if not self.realtime:
            return super().exchange(request)
        wire,out=encode_frame(request),ctypes.create_string_buffer(254)
        self.now=time.monotonic_ns()
        length=self.lib.r2_control_fixture_feed(wire,len(wire),self.now//1000,self.now//1000,out)
        assert length
        response=decode_frame(out.raw[:length])
        self.now=time.monotonic_ns()
        self.session.ingest(response,self.now)
        return response

    def step(self,*,healthy=True,advance=1_000_000):
        if not self.realtime:
            return super().step(healthy=healthy,advance=advance)
        self.now=time.monotonic_ns()
        self.lib.r2_control_fixture_step(0,0,self.now//1000,healthy)
        return self.feedback()

    def configured_disconnect(self):
        self.configure()
        self.exchange(self.session.stop_request(self.now))
        self.step()
        assert self.session.state==3 and self.session.device_fault==1
        self.lib.r2_control_fixture_link_connect(False)
        self.lib.r2_control_fixture_link_connect(True)


def restart_pump(pair):
    pair.configured_disconnect()
    pair.session=PicoMotorSession(b'12345678',b'\1'+bytes(31),session_id=789)
    stream=Stream(pair)
    owner=PicoControlOwner(stream,pair.session,monotonic_ns=lambda:pair.now)
    pump=PicoFinalPump(owner,pair.config)
    advance_until(pair,pump,lambda:pair.session.latest(pair.now) is not None)
    return pump,stream


def advance(pair,pump):
    pair.now+=1_000_000
    pair.lib.r2_control_fixture_step(0,0,pair.now//1000,True)
    pair.fb_sequence+=1
    pair.lib.r2_control_fixture_link_publish(pair.fb_sequence,pair.now//1000)
    return pump.poll(pair.now)


def advance_until(pair,pump,predicate,maximum=90):
    for _ in range(maximum):
        advance(pair,pump)
        if predicate():
            return
    pytest.fail('bounded C motor-model state transition did not complete')


def sent(stream):
    parser=WireParser()
    return [frame for part in stream.writes for frame in parser.feed(part)]


def permit(feedback):
    return McuActuatorPermit(feedback.boot_id,feedback.session_id,feedback.arm_epoch,
        feedback.config_revision,feedback.config_crc32)


def final(now,feedback,*,arm=True,permission=None):
    context=TickContext(now,now)
    validity=MotionValidity(context,now+100_000_000,'R2B4_ODOM_LOCAL','VELOCITY')
    target=WheelServoTarget(0. if arm else .2,0. if arm else .2,now,
        validity.valid_until_ns,validity,arm_zero=arm,mcu_permit=permission or permit(feedback))
    return FinalActuation(context,None,None,True,SafetyDecision.ALLOW,'CLEAR',wheel_servo=target)


def assert_zero(pair):
    assert pair.lib.r2_control_fixture_applied(0)==pair.lib.r2_control_fixture_applied(1)==0.


def test_motion_target_owns_no_drive_state_and_lease_expiry_keeps_acquisition(motor_library,config):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    session=pair.session
    try:
        # A normal L12 motion target authorizes only the zero recovery stages.
        # The owner consumes it at ARM; a new generation-qualified target is
        # required before any nonzero GOAL can be transmitted.
        stopped=session.latest(pair.now).feedback
        pump.submit(final(pair.now,stopped,arm=False),0)
        advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
        assert_zero(pair)
        assert Kind.GOAL not in [f.kind for f in sent(stream)]
        # A delayed pre-CLEAR host snapshot after ARM is restrictive old work.
        pump.submit(final(pair.now,stopped,arm=False),0)
        advance_until(pair,pump,lambda:pump._command is None)
        assert_zero(pair)
        pump.submit(final(pair.now,session.latest(pair.now).feedback,arm=False),0)
        advance_until(pair,pump,lambda:session.state==2 and pair.lib.r2_control_fixture_applied(0)>0)
        old=session.latest(pair.now).feedback
        for _ in range(120):
            advance(pair,pump)
        assert session.state==3 and session.device_fault==2 and not session.fault
        assert session.latest_measurement(pair.now) is not None
        assert session.latest_measurement(pair.now).feedback.capture_us>old.capture_us
        assert_zero(pair)
        operations=len(sent(stream))
        pump.submit(final(pair.now,old,arm=False),0)
        advance_until(pair,pump,lambda:pump._command is None)
        assert all(f.kind not in (Kind.CLEAR_STOP,Kind.ARM_ZERO,Kind.GOAL) for f in sent(stream)[operations:])
        fresh=session.latest(pair.now).feedback
        pump.submit(final(pair.now,fresh,arm=False),0)
        advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
        assert_zero(pair)
        pump.submit(final(pair.now,session.latest(pair.now).feedback,arm=False),0)
        advance_until(pair,pump,lambda:session.state==2 and pair.lib.r2_control_fixture_applied(0)>0)
        assert not session.fault
    finally:
        pump.owner.close()


def test_repeated_stopped_ticks_do_not_cancel_clock_sync(motor_library,config):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    session=pair.session
    operations=len(sent(stream))
    try:
        for generation in range(1,1501):
            pump.restrict(generation)
            observation=advance(pair,pump)
        assert session.latest_measurement(pair.now) is not None
        assert session.clock.revision>3 and not session.fault
        assert all(f.kind in (Kind.HELLO,Kind.TIME_SYNC) for f in sent(stream)[operations:])
        assert_zero(pair)
    finally:
        pump.owner.close()


def test_clean_disconnect_new_hello_retains_read_only_input_until_explicit_zero_permit(motor_library,config):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    session=pair.session
    try:
        assert session.hello.capabilities==7 and session.hello.boot_id==123
        assert session.state==3 and session.device_fault==1 and not session.config_confirmed
        stopped_epoch=session.epoch
        for _ in range(25):
            advance(pair,pump)
        assert session.epoch==stopped_epoch and session.state==3
        assert {frame.kind for frame in sent(stream)} <= {Kind.HELLO,Kind.TIME_SYNC}
        observation=session.latest(pair.now)
        assert observation and observation.feedback.measurement_metadata
        assert not observation.config_confirmed and not observation.post_commit_baseline
        assert_zero(pair)
        pump.submit(final(pair.now,observation.feedback),0)
        advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
        assert session.config_confirmed and session.epoch==stopped_epoch+1
        operations=[f.kind for f in sent(stream) if f.kind not in (Kind.HELLO,Kind.TIME_SYNC)]
        assert operations==[Kind.CLEAR_STOP,Kind.CONFIG,Kind.ARM_ZERO]
        assert_zero(pair)
    finally:
        pump.owner.close()


@pytest.mark.parametrize('changed',('arm_epoch','config_revision','config_crc32'))
def test_motor_capability_rejects_stale_closed_permit_before_any_recovery_write(motor_library,config,changed):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    feedback=pair.session.latest(pair.now).feedback
    permission=replace(permit(feedback),**{changed:getattr(permit(feedback),changed)+1})
    pump.submit(final(pair.now,feedback,permission=permission),0)
    try:
        with pytest.raises(ProtocolFault,match='generation changed|identity/configuration changed'):
            advance(pair,pump)
        assert pair.session.state==3 and not pair.session.config_confirmed
        assert all(f.kind not in (Kind.CLEAR_STOP,Kind.ARM_ZERO,Kind.GOAL) for f in sent(stream))
        assert_zero(pair)
    finally:
        pump.owner.close()


@pytest.mark.parametrize('interrupted',(Kind.CLEAR_STOP,Kind.CONFIG,Kind.ARM_ZERO))
def test_stop_generation_revokes_each_pending_zero_permit_recovery_stage(motor_library,config,interrupted):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    session=pair.session
    pump.submit(final(pair.now,session.latest(pair.now).feedback),0)
    try:
        advance_until(pair,pump,lambda:session.pending is not None
            and session.pending.frame.kind==interrupted)
        # The request is queued by the pump after owner.poll; STOP must replace
        # it before transmission, including a queued ARM_ZERO.
        assert session.pending.frame.sequence>pump.owner._sent_sequence
        pump.restrict(1)
        advance_until(pair,pump,lambda:session.state==3 and session.pending is None)
        for _ in range(25):
            advance(pair,pump)
        assert session.state==3 and session.device_fault==1
        assert not session.config_confirmed and pump._command is None
        operations=[frame.kind for frame in sent(stream)]
        assert Kind.ARM_ZERO not in operations and Kind.GOAL not in operations
        assert operations[-1]==Kind.STOP
        assert_zero(pair)
    finally:
        pump.owner.close()


@pytest.mark.parametrize('arm', (False, True))
@pytest.mark.parametrize('older', (False, True))
def test_own_acknowledged_stop_discards_retired_host_permit_without_rearming(motor_library,config,arm,older):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    session=pair.session
    pump.submit(final(pair.now,session.latest(pair.now).feedback),0)
    advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
    pump.submit(final(pair.now,session.latest(pair.now).feedback,arm=False),0)
    advance_until(pair,pump,lambda:session.state==2 and pair.lib.r2_control_fixture_applied(0)>0)
    old_feedback=session.latest(pair.now).feedback
    pump.restrict(1)
    advance_until(pair,pump,lambda:session.state==3 and session.pending is None)
    assert session.epoch==old_feedback.arm_epoch+1
    operations=len(sent(stream))
    try:
        # L12 may recover from a one-tick safety STOP before the host receives
        # the STOP ACK's new epoch. Neither old GOAL nor old zero permit is work.
        for _ in range(3):
            permission=permit(old_feedback)
            if older:
                permission=replace(permission,arm_epoch=permission.arm_epoch-1)
            pump.submit(final(pair.now,old_feedback,arm=arm,permission=permission),1)
            advance_until(pair,pump,lambda:pump._command is None)
            assert session.state==3 and session.device_fault==1
            assert_zero(pair)
        assert all(frame.kind in (Kind.HELLO,Kind.TIME_SYNC) for frame in sent(stream)[operations:])
        # Fresh L12 zero authority must still take the full normal recovery.
        pump.submit(final(pair.now,session.latest(pair.now).feedback),1)
        advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
        assert_zero(pair)
        assert [f.kind for f in sent(stream)[operations:] if f.kind not in (Kind.HELLO,Kind.TIME_SYNC)] == [
            Kind.CLEAR_STOP,Kind.CONFIG,Kind.ARM_ZERO]
    finally:
        pump.owner.close()


@pytest.mark.parametrize('changed,delta', (
    ('boot_id',1), ('session_id',1), ('config_revision',1), ('config_crc32',1),
    ('arm_epoch',2),
))
def test_own_stop_never_hides_unrelated_permission_mismatch(motor_library,config,changed,delta):
    pair=MotorPair(motor_library,config)
    pump,stream=restart_pump(pair)
    session=pair.session
    pump.submit(final(pair.now,session.latest(pair.now).feedback),0)
    advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
    old_feedback=session.latest(pair.now).feedback
    pump.restrict(1)
    advance_until(pair,pump,lambda:session.state==3 and session.pending is None)
    operations=len(sent(stream))
    old=permit(old_feedback)
    permission=replace(old,**{changed:getattr(old,changed)+delta})
    pump.submit(final(pair.now,old_feedback,permission=permission),1)
    try:
        with pytest.raises(ProtocolFault,match='generation changed|identity/configuration changed'):
            advance_until(pair,pump,lambda:pump._command is None)
        assert_zero(pair)
        assert all(f.kind not in (Kind.CLEAR_STOP,Kind.ARM_ZERO,Kind.GOAL) for f in sent(stream)[operations:])
    finally:
        pump.owner.close()


def test_terminal_session_fault_still_delivers_stop_before_transport_close(motor_library,config):
    pair = MotorPair(motor_library,config)
    pump, stream = restart_pump(pair)
    session = pair.session
    pump.submit(final(pair.now,session.latest(pair.now).feedback),0)
    advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
    pump.submit(final(pair.now,session.latest(pair.now).feedback,arm=False),0)
    advance_until(pair,pump,lambda:session.state==2 and pair.lib.r2_control_fixture_applied(0)>0)
    operations = len(sent(stream))
    with pytest.raises(ProtocolFault,match='injected terminal session fault'):
        session._fail('injected terminal session fault')
    assert session.hello is None  # STOP uses only the prior validated identity.
    assert pump.owner.stop_and_close(timeout_s=.1,poll_interval_s=.0001)
    assert stream.closed
    assert [frame.kind for frame in sent(stream)[operations:]] == [Kind.STOP]
    assert_zero(pair)  # Stream.close has no native disconnect/zero side effect.


def test_shutdown_finishes_only_the_existing_partial_frame_then_stops(motor_library,config):
    pair = MotorPair(motor_library,config)
    pump, stream = restart_pump(pair)
    session = pair.session
    pump.submit(final(pair.now,session.latest(pair.now).feedback),0)
    advance_until(pair,pump,lambda:session.state==1 and session.pending is None)
    session.final_request(final(pair.now,session.latest(pair.now).feedback,arm=False),now_ns=pair.now)
    stream.write_limit = 5
    pump.owner.poll()
    assert pump.owner._offset == 5
    assert pump.owner.stop_and_close(timeout_s=.1,poll_interval_s=.0001)
    assert [frame.kind for frame in sent(stream)][-2:] == [Kind.GOAL,Kind.STOP]
    assert_zero(pair)


class RestartedMotorTransport(MemoryMotorTransport):
    """Two HELLO owners against one native MCU boot and retained CONFIG."""
    def __init__(self,library,blob,identity):
        super().__init__(library,blob,identity)
        previous=MotorPair(library,blob,identity,realtime=True)
        previous.configured_disconnect()
        self.lib=previous.lib


class RestartedMotorFactory:
    def __init__(self,library,blob,identity):
        self.library,self.blob,self.identity=library,blob,identity

    def __call__(self,config):
        return RestartedMotorTransport(self.library,self.blob,self.identity)


class FailingActiveMotorTransport(MemoryMotorTransport):
    """Record native STOP/application before close after an owner exception."""
    def __init__(self,library,blob,identity,stopped_before_close):
        super().__init__(library,blob,identity)
        self.stopped_before_close = stopped_before_close
        self.failed_once = False
        self.parser = WireParser()
        self.stop_seen = False
        self.lib.r2_control_fixture_applied.argtypes = [ctypes.c_uint]
        self.lib.r2_control_fixture_applied.restype = ctypes.c_double

    def write(self,data):
        result = super().write(data)
        self.stop_seen |= any(frame.kind == Kind.STOP for frame in self.parser.feed(data))
        return result

    def read(self,size):
        result = super().read(size)
        if not self.failed_once and self.lib.r2_control_fixture_applied(0)>0:
            self.failed_once = True
            raise RuntimeError('injected active owner failure')
        return result

    def close(self):
        self.stopped_before_close.value = int(self.failed_once and self.stop_seen
            and self.lib.r2_control_fixture_applied(0)==0.
            and self.lib.r2_control_fixture_applied(1)==0.)
        super().close()


class FailingActiveMotorFactory:
    def __init__(self,library,blob,identity,stopped_before_close):
        self.library,self.blob,self.identity = library,blob,identity
        self.stopped_before_close = stopped_before_close

    def __call__(self,config):
        return FailingActiveMotorTransport(self.library,self.blob,self.identity,self.stopped_before_close)


def test_spawn_exception_stops_before_close_preserves_original_error_and_rejects_more_motion(motor_library):
    import multiprocessing as mp
    h,p,s,c = pico_documents()
    c['drive']['timing']['maximum_sample_gap_us'] = 100_000
    cfg = ConfigResolver.from_documents(h,p,s,c)
    inputs, provider = cfg.runtime.sensor_inputs.inputs, cfg.runtime.composition.motor_output
    blob = drive_config(cfg,revision=provider.config_revision,timing=provider.timing)
    proof = mp.get_context('spawn').RawValue('B',0)
    process = PicoDriveProcess(provider,inputs,blob,transport_factory=FailingActiveMotorFactory(
        motor_library,blob,encoder_identity(inputs),proof))
    try:
        feedback = process.latest_observation(time.monotonic_ns()).feedback
        process.write(final(time.monotonic_ns(),feedback))
        armed = wait_for(lambda:(o if (o:=process.latest_observation(time.monotonic_ns()))
            and o.feedback.state==1 else None))
        process.write(final(time.monotonic_ns(),armed.feedback,arm=False))
        wait_for(lambda:process.failed)
        process._process.join(1.)
        assert not process._process.is_alive() and proof.value == 1
        assert process.latest_observation(time.monotonic_ns()) is None
        assert 'RuntimeError:injected active owner failure' in process.failure_reason
        assert 'shutdown STOP acknowledged=True' in process.failure_reason
        generation = process._stop_generation.value
        now = time.monotonic_ns()
        stop = FinalActuation(TickContext(now,now),0.,0.,False,SafetyDecision.STOP,'STOP','TEST_STOP')
        with pytest.raises(OSError,match='injected active owner failure'):
            process.write(stop)
        assert process._stop_generation.value == generation+1
        with pytest.raises(OSError,match='injected active owner failure'):
            process.write(final(time.monotonic_ns(),armed.feedback,arm=False))
    finally:
        process.close()


def test_spawn_restart_exposes_stopped_input_and_discards_retired_clear_epoch(motor_library):
    h,p,s,c=pico_documents()
    c['drive']['timing']['maximum_sample_gap_us']=100_000
    cfg=ConfigResolver.from_documents(h,p,s,c)
    inputs=cfg.runtime.sensor_inputs.inputs
    provider=cfg.runtime.composition.motor_output
    blob=drive_config(cfg,revision=provider.config_revision,timing=provider.timing)
    process=PicoDriveProcess(provider,inputs,blob,
        transport_factory=RestartedMotorFactory(motor_library,blob,encoder_identity(inputs)))
    try:
        first=process.latest_observation(time.monotonic_ns())
        assert first.feedback.boot_id==123 and first.feedback.state==3 and first.feedback.fault==1
        assert first.feedback.arm_epoch==3 and not first.config_confirmed
        sample=process.encoder_source.read(TickContext(0,time.monotonic_ns())).samples[0].mcu_wheel
        assert sample.state==3 and sample.left_output_ppm==sample.right_output_ppm==0
        time.sleep(.025)
        still=process.latest_observation(time.monotonic_ns())
        assert still.feedback.state==3 and still.feedback.arm_epoch==first.feedback.arm_epoch
        process.write(final(time.monotonic_ns(),still.feedback))
        armed=wait_for(lambda:(o if (o:=process.latest_observation(time.monotonic_ns()))
            and o.feedback.state==1 else None))
        assert armed.feedback.arm_epoch==first.feedback.arm_epoch+1
        assert armed.feedback.left_output_ppm==armed.feedback.right_output_ppm==0
        # A later canonical target with the prior MCU epoch cannot become GOAL.
        stale=replace(permit(armed.feedback),arm_epoch=first.feedback.arm_epoch)
        process.write(final(time.monotonic_ns(),armed.feedback,arm=False,permission=stale))
        time.sleep(.025)
        current=process.latest_observation(time.monotonic_ns())
        assert not process.failed and current is not None
        assert current.feedback.state==1
        assert current.feedback.left_output_ppm==current.feedback.right_output_ppm==0
        process.write(final(time.monotonic_ns(),current.feedback,arm=False))
        active=wait_for(lambda:(o if (o:=process.latest_observation(time.monotonic_ns()))
            and o.feedback.state==2 else None))
        assert active.feedback.applied_sequence>0
    finally:
        process.close()


@pytest.mark.parametrize('fault', (3, 4, 5))
def test_transient_mcu_fault_keeps_usb_and_requires_fresh_zero_recovery(motor_library, config, fault):
    pair = MotorPair(motor_library, config)
    pump, stream = restart_pump(pair)
    session = pair.session
    try:
        pump.submit(final(pair.now, session.latest(pair.now).feedback, arm=False), 0)
        advance_until(pair, pump, lambda: session.state == 1 and session.pending is None)
        pump.submit(final(pair.now, session.latest(pair.now).feedback, arm=False), 0)
        advance_until(pair, pump, lambda: session.state == 2 and pair.lib.r2_control_fixture_applied(0) > 0)
        old = session.latest(pair.now).feedback
        if fault == 3:
            pair.lib.r2_control_fixture_step(0, 0, pair.now//1000+1, False)
        elif fault == 4:
            pair.now += 4_000_000
            pair.lib.r2_control_fixture_step(0, 0, pair.now//1000, True)
        else:
            # Renew the finite goal normally, but supply no physical edges.
            for tick in range(250):
                if tick % 20 == 0 and session.latest(pair.now) is not None:
                    pump.submit(final(pair.now, session.latest(pair.now).feedback, arm=False), 0)
                advance(pair, pump)
                if session.state == 3:
                    break
        advance_until(pair, pump, lambda: session.state == 3 and session.device_fault == fault)
        assert not session.fault and not stream.closed
        assert_zero(pair)
        assert session.latest_measurement(pair.now) is not None
        operations = len(sent(stream))
        # Even current permission cannot clear during the stopped cooldown.
        pump.submit(final(pair.now, session.latest(pair.now).feedback, arm=False), 0)
        for _ in range(550):
            advance(pair, pump)
            assert_zero(pair)
        assert session.state == 3  # That command expired; recovery never renews it.
        assert all(f.kind not in (Kind.CLEAR_STOP, Kind.ARM_ZERO, Kind.GOAL) for f in sent(stream)[operations:])
        pump.submit(final(pair.now, old, arm=False), 0)
        advance_until(pair, pump, lambda: pump._command is None)
        assert session.state == 3 and not session.fault
        pump.submit(final(pair.now, session.latest(pair.now).feedback, arm=False), 0)
        advance_until(pair, pump, lambda: session.state == 1 and session.pending is None)
        assert_zero(pair)
        assert session.epoch > old.arm_epoch
        pump.submit(final(pair.now, session.latest(pair.now).feedback, arm=False), 0)
        advance_until(pair, pump, lambda: session.state == 2 and pair.lib.r2_control_fixture_applied(0) > 0)
        assert not session.fault and not stream.closed
    finally:
        pump.owner.close()
