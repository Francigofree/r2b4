"""Strict paired provider and canonical zero-permit startup, without devices."""
from dataclasses import asdict, replace
import json
from pathlib import Path

import pytest

from rig import ROOT, resolved_config
from test_pico_drive_control import config, native, pair, Stream
from v3.adapters.pico_drive import Kind, ProtocolFault
from v3.adapters.pico_drive_config import PicoTiming, drive_config
from v3.adapters.pico_drive_control import PicoControlOwner, PicoControlSession
from v3.adapters.pico_drive_process import PicoFinalPump
from v3.capture_encoding import encode_value
from v3.config import ConfigResolver, ResolvedRobotConfig
from v3.contracts import FinalActuation, MotionValidity, SafetyDecision, TickContext, WheelServoTarget
from v3.pico_config import PicoDriveConfig, encoder_identity
from v3.replay import _decode_production_value


def pico_documents():
    h,p,s,c=[json.loads((ROOT/'conf'/name).read_text()) for name in
             ('hardver.json','fizika.json','speed_map.json','vezerles.json')]
    h['drive']={'provider':'pico2w','port':'/dev/serial/by-id/usb-R2B4_Pico_12345678','board_id_hex':'3132333435363738'}
    h['motorok']['bal_oldal'].update(gpio_in1=4,gpio_in2=5)
    h['motorok']['jobb_oldal'].update(gpio_in1=6,gpio_in2=7)
    h['encoderek'].update(bal_a_pin=0,bal_b_pin=1,jobb_a_pin=2,jobb_b_pin=3)
    c['motor']['pwm_backend']='pico2w'
    c['drive']={'provider':'pico2w','timing':asdict(PicoTiming()),'config_revision':7,
                'maximum_feedback_age_ns':100_000_000,'ready_timeout_s':2.,'stop_timeout_s':.5,'poll_interval_s':.001}
    return h,p,s,c


def test_strict_provider_closes_one_geometry_servo_and_config_snapshot():
    cfg=ConfigResolver.from_documents(*pico_documents())
    provider=cfg.runtime.composition.motor_output
    assert isinstance(provider,PicoDriveConfig)
    assert provider.encoder_pins==(0,1,2,3) and provider.pins==(4,5,6,7)
    servo=cfg.runtime.composition.live_control.control.servo_control
    assert servo.require_mcu_feedback and servo.maximum_lease_ns==provider.timing.maximum_lease_us*1000
    blob=drive_config(cfg,revision=provider.config_revision,timing=provider.timing)
    assert blob.revision==7 and len(blob.data)>124
    assert len(encoder_identity(cfg.runtime.sensor_inputs.inputs))==32
    assert _decode_production_value(encode_value(cfg),ResolvedRobotConfig,'cfg')==cfg
    # Verify the unpaired GPIO mode explicitly, independent of the live robot.
    h,p,s,c=pico_documents()
    h.pop('drive'); c.pop('drive'); c['motor']['pwm_backend']='lgpio'
    assert ConfigResolver.from_documents(h,p,s,c).runtime.composition.live_control.control.servo_control is None


@pytest.mark.parametrize('tick_ns', (10_000_000,20_000_000,40_000_000))
def test_pico_lease_reserve_uses_the_resolved_control_cadence(tick_ns):
    from v3.adapters.pico_drive import CLOCK_MAXIMUM_UNCERTAINTY_NS, DEADLINE_REACTION_GUARD_US
    h,p,s,c=pico_documents()
    c['runtime']['tick_period_ns']=tick_ns
    cfg=ConfigResolver.from_documents(h,p,s,c)
    servo=cfg.runtime.composition.live_control.control.servo_control
    assert cfg.runtime.tick_period_ns==tick_ns
    assert servo.minimum_lease_ns==tick_ns+CLOCK_MAXIMUM_UNCERTAINTY_NS+DEADLINE_REACTION_GUARD_US*1000
    assert servo.minimum_lease_ns<servo.maximum_lease_ns


@pytest.mark.parametrize('bad',('missing_policy','missing_hardware','rp1_writer','other_encoder','port','board','pins','timing','extra'))
def test_mixed_or_ambiguous_pico_config_rejected_before_any_device_open(bad):
    h,p,s,c=pico_documents()
    if bad=='missing_policy': c.pop('drive')
    elif bad=='missing_hardware': h.pop('drive')
    elif bad=='rp1_writer': c['motor']['pwm_backend']='rp1'
    elif bad=='other_encoder': c['drive']['provider']='gpio'
    elif bad=='port': h['drive']['port']='/dev/ttyACM0'
    elif bad=='board': h['drive']['board_id_hex']='auto'
    elif bad=='pins': h['encoderek']['bal_a_pin']=8
    elif bad=='timing': c['drive']['timing']['servo_period_us']=0
    else: c['drive']['unknown']=1
    with pytest.raises((ValueError,TypeError)):
        ConfigResolver.from_documents(h,p,s,c)


def setup_pump(p):
    # Reuse the actual native USB stream/core; discard Pair's earlier session.
    assert p.lib.r2_control_fixture_reset(p.config.data,len(p.config.data))
    session=PicoControlSession(b'12345678',b'\1'+bytes(31),session_id=789)
    stream=Stream(p)
    owner=PicoControlOwner(stream,session,monotonic_ns=lambda:p.now)
    return PicoFinalPump(owner,p.config),session,stream


def cycle(p,pump,count=1):
    for _ in range(count):
        p.now+=1_000_000
        p.lib.r2_control_fixture_step(0,0,p.now//1000,True)
        p.fb_sequence+=1
        p.lib.r2_control_fixture_link_publish(p.fb_sequence,p.now//1000)
        pump.poll(p.now)


def final(p,*,arm=False,enabled=True,offset=0,lease=50_000_000):
    now=p.now+offset
    ctx=TickContext(now,now)
    if not enabled:
        return FinalActuation(ctx,0.,0.,False,SafetyDecision.STOP,'STOP','TEST_STOP')
    validity=MotionValidity(ctx,now+lease,'R2B4_ODOM_LOCAL','VELOCITY')
    target=WheelServoTarget(0. if arm else .2,0. if arm else .2,now,now+lease,validity,arm_zero=arm)
    return FinalActuation(ctx,None,None,True,SafetyDecision.ALLOW,'CLEAR',wheel_servo=target)


def test_technical_config_never_arms_and_zero_final_is_one_arm_identity(pair):
    p=pair; pump,s,stream=setup_pump(p)
    cycle(p,pump,70)
    assert s.config_confirmed and s.state==0, (s.state,s.pending,s.pending_sync,s.transfer.phase if s.transfer else None,s.feedback,s.hello)
    assert not s._armed_epoch
    pump.submit(final(p,arm=True),0)
    for _ in range(12):
        cycle(p,pump)
        if s.state==1 and s.pending is None: break
    assert s.state==1 and s._armed_epoch
    arm_sequence=s.sequence
    cycle(p,pump,4)
    assert s.sequence==arm_sequence  # Same permit never creates repeated ARM.
    pump.submit(final(p),0); cycle(p,pump,12)
    assert s.state==2 and p.lib.r2_control_fixture_output(0)>0
    cycle(p,pump,55)
    assert p.lib.r2_control_fixture_output(0)==0
    cycle(p,pump,20)
    assert s.state==3 and s.device_fault==2, (s.state,s.pending,s.feedback,s.observation)
    cycle(p,pump,5)
    assert s.state==3  # Telemetry is not a recovery permission.


def test_stop_dominates_old_positive_work_and_clear_needs_new_zero_permit(pair):
    p=pair; pump,s,stream=setup_pump(p)
    cycle(p,pump,70)
    pump.restrict(1)
    # Previous-generation commands cannot enter through the process boundary;
    # the pump independently discards work on a new restrictive generation.
    cycle(p,pump,12)
    assert s.state==3 and not s.config_confirmed
    cycle(p,pump,8)
    assert s.state==3
    pump.submit(final(p,arm=True,lease=100_000_000),1)
    for _ in range(65):
        cycle(p,pump)
        if s.state==1 and s.pending is None: break
    assert s.state==1 and s.config_confirmed, (s.state,s.config_confirmed,s.pending,s.pending_sync,s.feedback,s.observation,pump._command,s._baseline_after_ns)
    assert p.lib.r2_control_fixture_output(0)==p.lib.r2_control_fixture_output(1)==0
    pump.submit(final(p),1); cycle(p,pump,10)
    assert s.state==2
    pump.submit(final(p,enabled=False),2); cycle(p,pump,10)
    assert s.state==3 and p.lib.r2_control_fixture_output(0)==p.lib.r2_control_fixture_output(1)==0


def test_expired_zero_permit_never_arms(pair):
    p=pair; pump,s,stream=setup_pump(p)
    cycle(p,pump,70)
    pump.submit(final(p,arm=True,offset=-60_000_000),0)
    cycle(p,pump,10)
    assert s.state==3 and not s._armed_epoch


# This process fixture compiles the real C core, USB link and output policy.
# It contains no hardware driver or serial fd; the transport is memory only.
@pytest.fixture(scope='module')
def motor_library(tmp_path_factory):
    import shutil, subprocess
    cc=shutil.which('cc')
    if cc is None: pytest.skip('native C compiler required')
    directory=ROOT/'firmware/pico_drive'
    target=tmp_path_factory.mktemp('pico_motor_process')/'fixture.so'
    subprocess.run([cc,'-std=c11','-shared','-fPIC','-Wall','-Wextra','-Werror',
        '-I',str(directory/'include'),'-I',str(directory/'vendor/cobs'),
        *(str(directory/name) for name in ('src/drive_core.c','src/drive_motor.c','src/drive_protocol.c',
          'src/drive_control_protocol.c','src/drive_control_link.c','vendor/cobs/cobs.c','tests/motor_control_fixture.c')),
        '-lm','-o',str(target)],check=True,capture_output=True,text=True)
    return str(target)


class MemoryMotorTransport:
    def __init__(self,library,blob,identity):
        import ctypes
        self.ctypes=ctypes
        self.lib=ctypes.CDLL(library)
        ptr,size,u64=ctypes.c_void_p,ctypes.c_size_t,ctypes.c_uint64
        lib=self.lib
        lib.r2_control_fixture_reset.argtypes=[ptr,size]
        lib.r2_control_fixture_reset.restype=ctypes.c_bool
        lib.r2_control_fixture_identity.argtypes=[ptr,ptr]
        lib.r2_control_fixture_motor.argtypes=[ctypes.c_bool]
        lib.r2_control_fixture_motor.restype=ctypes.c_bool
        lib.r2_control_fixture_step.argtypes=[ctypes.c_uint32,ctypes.c_uint32,u64,ctypes.c_bool]
        lib.r2_control_fixture_link_feed.argtypes=[ptr,size,u64,u64]
        lib.r2_control_fixture_link_feed.restype=ctypes.c_bool
        lib.r2_control_fixture_link_tx.argtypes=[ptr]
        lib.r2_control_fixture_link_tx.restype=size
        lib.r2_control_fixture_link_publish.argtypes=[u64,u64]
        assert lib.r2_control_fixture_reset(blob.data,len(blob.data))
        lib.r2_control_fixture_identity(b'12345678',identity)
        assert lib.r2_control_fixture_motor(True)
        self.sequence=0
    def write(self,data):
        import time
        now=time.monotonic_ns()//1000
        assert self.lib.r2_control_fixture_link_feed(data,len(data),now,now)
        return len(data)
    def read(self,size):
        import time
        now=time.monotonic_ns()//1000
        self.lib.r2_control_fixture_step(0,0,now,True)
        self.sequence+=1
        self.lib.r2_control_fixture_link_publish(self.sequence,now)
        out=self.ctypes.create_string_buffer(64)
        length=self.lib.r2_control_fixture_link_tx(out)
        return out.raw[:length]
    def close(self): self.lib.r2_control_fixture_disconnect()


class MemoryMotorFactory:
    def __init__(self,library,blob,identity):
        self.library,self.blob,self.identity=library,blob,identity
    def __call__(self,config):
        return MemoryMotorTransport(self.library,self.blob,self.identity)


class SparseFeedbackTransport(MemoryMotorTransport):
    def read(self,size):
        import time
        now=time.monotonic_ns()//1000
        self.lib.r2_control_fixture_step(0,0,now,True)
        if now-getattr(self,'last_feedback_us',0)>=20_000:
            self.sequence+=1
            self.lib.r2_control_fixture_link_publish(self.sequence,now)
            self.last_feedback_us=now
        out=self.ctypes.create_string_buffer(64)
        length=self.lib.r2_control_fixture_link_tx(out)
        return out.raw[:length]


class SparseFeedbackFactory(MemoryMotorFactory):
    def __call__(self,config):
        return SparseFeedbackTransport(self.library,self.blob,self.identity)


class AcquisitionLossTransport(MemoryMotorTransport):
    def read(self, size):
        import time
        now = time.monotonic_ns()//1000
        if not hasattr(self, 'loss_at'):
            self.loss_at = now+400_000
        if now >= self.loss_at:
            self.lib.r2_control_fixture_step(0, 0, now, False)
        return super().read(size)


class AcquisitionLossFactory(MemoryMotorFactory):
    def __call__(self, config):
        return AcquisitionLossTransport(self.library, self.blob, self.identity)


def test_spawn_keeps_usb_owner_alive_during_unhealthy_acquisition(motor_library):
    import time
    from v3.adapters.pico_drive_process import PicoDriveProcess
    resolved = ConfigResolver.from_documents(*pico_documents())
    provider, inputs = resolved.runtime.composition.motor_output, resolved.runtime.sensor_inputs.inputs
    blob = drive_config(resolved, revision=provider.config_revision, timing=provider.timing)
    process = PicoDriveProcess(provider, inputs, blob, transport_factory=AcquisitionLossFactory(
        str(motor_library), blob, encoder_identity(inputs)))
    try:
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            process.latest_observation(time.monotonic_ns())
            if process.failed:
                break
            time.sleep(.005)
        assert not process.failed
        assert process.failure_reason is None
        assert process._process.is_alive()
        sample = process.latest_observation(time.monotonic_ns())
        assert sample.feedback.state == 3 and sample.feedback.fault == 3
        assert sample.feedback.left_output_ppm == sample.feedback.right_output_ppm == 0
    finally:
        process.close()


def test_detaching_motion_consumer_revokes_pwm_without_stopping_count_measurement(motor_library):
    import time
    from test_pico_owner_recovery import final as approved_final, wait_for
    from v3.adapters.pico_drive_process import PicoDriveProcess
    resolved = ConfigResolver.from_documents(*pico_documents())
    provider, inputs = resolved.runtime.composition.motor_output, resolved.runtime.sensor_inputs.inputs
    blob = drive_config(resolved, revision=provider.config_revision, timing=provider.timing)
    process = PicoDriveProcess(provider, inputs, blob, transport_factory=MemoryMotorFactory(
        str(motor_library), blob, encoder_identity(inputs)))
    try:
        first = process.latest_observation(time.monotonic_ns())
        process.write(approved_final(time.monotonic_ns(), first.feedback))
        armed = wait_for(lambda: (value if (value := process.latest_observation(time.monotonic_ns()))
                                 and value.feedback.state == 1 else None))
        process.write(approved_final(time.monotonic_ns(), armed.feedback, arm=False))
        active = wait_for(lambda: (value if (value := process.latest_observation(time.monotonic_ns()))
                                  and value.feedback.state == 2 else None))
        generation = process._stop_generation.value
        process.revoke_motion()
        stopped = wait_for(lambda: (value if (value := process.latest_observation(time.monotonic_ns()))
                                   and value.feedback.state == 3 else None))
        assert process._stop_generation.value == generation+1
        assert stopped.feedback.left_output_ppm == stopped.feedback.right_output_ppm == 0
        later = wait_for(lambda: (value if (value := process.latest_observation(time.monotonic_ns()))
                                 and value.feedback.capture_us > stopped.feedback.capture_us+20_000 else None))
        assert later.feedback.boot_id == active.feedback.boot_id
        assert later.feedback.session_id == active.feedback.session_id
        assert process._process.is_alive() and not process.closed and not process.failed
        sample = process.encoder_source.read(TickContext(0, time.monotonic_ns()))
        assert sample.health.state.value == "OK" and sample.samples[0].mcu_wheel is not None
        assert sample.samples[0].captured_monotonic_ns <= time.monotonic_ns()
    finally:
        process.close()


def test_spawn_publishes_measurements_rather_than_each_usb_poll(motor_library):
    import time
    from v3.adapters.pico_drive_process import PicoDriveProcess
    h,p,s,c=pico_documents()
    c['drive']['poll_interval_s']=.0001
    resolved=ConfigResolver.from_documents(h,p,s,c)
    provider=resolved.runtime.composition.motor_output
    inputs=resolved.runtime.sensor_inputs.inputs
    blob=drive_config(resolved,revision=provider.config_revision,timing=provider.timing)
    process=PicoDriveProcess(provider,inputs,blob,transport_factory=SparseFeedbackFactory(
        str(motor_library),blob,encoder_identity(inputs)))
    try:
        first=process.latest_observation(time.monotonic_ns())
        before=process._revision
        time.sleep(.15)
        last=process.latest_observation(time.monotonic_ns())
        assert first is not None and last is not None
        measurements=last.feedback.sequence-first.feedback.sequence
        publications=process._revision-before
        assert measurements>0
        assert 0<publications<=measurements+2
        assert not process.failed
    finally:
        process.close()


def wait_for(predicate,timeout=2.):
    import time
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        value=predicate()
        if value: return value
        time.sleep(.002)
    raise AssertionError('bounded memory process state did not arrive')


def test_real_spawn_owner_pairs_cached_measurement_with_canonical_final_and_fails_closed(motor_library):
    import time
    from v3.contracts import McuActuatorPermit
    from v3.adapters.pico_drive_process import PicoDriveProcess
    h,p,s,c=pico_documents()
    # The model's acquisition is driven by the host test scheduler; this is a
    # software process test, not a claim about a 1 kHz physical acquisition.
    c['drive']['timing']['maximum_sample_gap_us']=100_000
    cfg=ConfigResolver.from_documents(h,p,s,c)
    inputs=cfg.runtime.sensor_inputs.inputs
    provider=cfg.runtime.composition.motor_output
    blob=drive_config(cfg,revision=provider.config_revision,timing=provider.timing)
    process=PicoDriveProcess(provider,inputs,blob,
        transport_factory=MemoryMotorFactory(motor_library,blob,encoder_identity(inputs)))
    source=process.encoder_source
    try:
        assert process.owns_source(source) and not process.owns_source(object())
        snapshot=source.read(TickContext(0,time.monotonic_ns()))
        assert snapshot.samples[0].mcu_wheel.state==0
        assert snapshot.samples[0].mcu_wheel.config_confirmed
        assert process._process.pid != __import__('os').getpid()
        now=time.monotonic_ns()
        validity=MotionValidity(TickContext(1,now),now+100_000_000,'R2B4_ODOM_LOCAL','VELOCITY')
        observation=process.latest_observation(now)
        fb=observation.feedback
        permit=McuActuatorPermit(fb.boot_id,fb.session_id,fb.arm_epoch,fb.config_revision,fb.config_crc32)
        target=WheelServoTarget(0.,0.,now,now+100_000_000,validity,arm_zero=True,mcu_permit=permit)
        process.write(FinalActuation(TickContext(1,now),None,None,True,SafetyDecision.ALLOW,'CLEAR',wheel_servo=target))
        def armed():
            o=process.latest_observation(time.monotonic_ns())
            return o if o and o.feedback.state==1 else None
        wait_for(armed)
        now=time.monotonic_ns()
        validity=MotionValidity(TickContext(2,now),now+100_000_000,'R2B4_ODOM_LOCAL','VELOCITY')
        observation=process.latest_observation(now)
        fb=observation.feedback
        permit=McuActuatorPermit(fb.boot_id,fb.session_id,fb.arm_epoch,fb.config_revision,fb.config_crc32)
        target=WheelServoTarget(.2,.2,now,now+100_000_000,validity,mcu_permit=permit)
        process.write(FinalActuation(TickContext(2,now),None,None,True,SafetyDecision.ALLOW,'CLEAR',wheel_servo=target))
        def moving():
            o=process.latest_observation(time.monotonic_ns())
            return o if o and o.feedback.state==2 and o.feedback.left_output_ppm else None
        applied=wait_for(moving)
        assert applied.feedback.right_output_ppm and applied.feedback.flags&16
        assert applied.feedback.output_applied_us
        now=time.monotonic_ns()
        process.write(FinalActuation(TickContext(3,now),0.,0.,False,SafetyDecision.STOP,'STOP','TEST_STOP'))
        def stopped():
            o=process.latest_observation(time.monotonic_ns())
            return o if o and o.feedback.state==3 else None
        halted=wait_for(stopped)
        assert halted.feedback.left_output_ppm==halted.feedback.right_output_ppm==0
        # A dead owner cannot supply cached freshness or accept another final.
        process._process.terminate(); process._process.join(1.)
        assert process.latest_observation(time.monotonic_ns()) is None
        with pytest.raises(OSError):
            process.write(FinalActuation(TickContext(4,time.monotonic_ns()),0.,0.,False,SafetyDecision.STOP,'STOP','TEST_STOP'))
    finally:
        process.close()
    assert process.closed and not process._process.is_alive()


def test_pico_fd_setup_is_exclusive_nonblocking_and_drops_dtr_on_last_close(monkeypatch):
    import stat
    from types import SimpleNamespace
    import v3.adapters.pico_drive_process as module
    provider=ConfigResolver.from_documents(*pico_documents()).runtime.composition.motor_output
    opened=[]; settings=[]; ioctls=[]
    monkeypatch.setattr(module.os,'open',lambda *args:opened.append(args) or 41)
    monkeypatch.setattr(module.os,'fstat',lambda fd:SimpleNamespace(st_mode=stat.S_IFCHR))
    monkeypatch.setattr(module.fcntl,'ioctl',lambda *args:ioctls.append(args))
    monkeypatch.setattr(module.termios,'tcgetattr',lambda fd:[0,0,0,0,0,0,[0]*32])
    monkeypatch.setattr(module.termios,'tcsetattr',lambda *args:settings.append(args))
    monkeypatch.setattr(module,'FdTransport',lambda fd:('nonblocking-transport',fd))
    assert module.open_pico_transport(provider)==('nonblocking-transport',41)
    assert opened[0][0]==provider.port
    assert opened[0][1]&module.os.O_NONBLOCK
    assert ioctls==[(41,module.termios.TIOCEXCL)]
    attrs=settings[0][2]
    assert attrs[2]&module.termios.HUPCL
    assert attrs[6][module.termios.VTIME]==0


def test_pico_tty_idle_binary_io_and_disconnect_use_real_kernel_semantics(monkeypatch):
    import os
    import select
    import v3.adapters.pico_drive_process as module

    provider=ConfigResolver.from_documents(*pico_documents()).runtime.composition.motor_output
    master,slave=os.openpty()
    transport=None
    try:
        slave_name=os.ttyname(slave)
        real_open=os.open

        def open_test_tty(path,flags):
            assert path==provider.port
            return real_open(slave_name,flags)

        monkeypatch.setattr(module.os,'open',open_test_tty)
        transport=module.open_pico_transport(provider)
        os.close(slave); slave=None
        # A quiet, connected CDC TTY must leave the owner alive. This used to
        # return a zero-byte kernel read which FdTransport classified as EOF.
        assert transport.read(64)==b''
        incoming=b'\x00\xff\r\n\x11\x13R2'
        assert os.write(master,incoming)==len(incoming)
        assert select.select([transport.fd],[],[],.5)[0]
        assert transport.read(64)==incoming
        assert transport.read(64)==b''
        outgoing=b'\xff\x00R2\n'
        assert transport.write(outgoing)==len(outgoing)
        assert select.select([master],[],[],.5)[0]
        assert os.read(master,64)==outgoing
        os.close(master); master=None
        with pytest.raises((OSError,ConnectionError)):
            transport.read(64)
    finally:
        if transport is not None: transport.close()
        if slave is not None: os.close(slave)
        if master is not None: os.close(master)


@pytest.mark.parametrize('bad',('not_character','exclusive','attributes'))
def test_pico_fd_setup_failure_closes_once_without_retry(monkeypatch,bad):
    import stat
    from types import SimpleNamespace
    import v3.adapters.pico_drive_process as module
    provider=ConfigResolver.from_documents(*pico_documents()).runtime.composition.motor_output
    opened=[]; closed=[]
    monkeypatch.setattr(module.os,'open',lambda *args:opened.append(args) or 41)
    monkeypatch.setattr(module.os,'close',lambda fd:closed.append(fd))
    monkeypatch.setattr(module.os,'fstat',lambda fd:SimpleNamespace(st_mode=stat.S_IFREG if bad=='not_character' else stat.S_IFCHR))
    def ioctl(*args):
        if bad=='exclusive': raise OSError('exclusive failure')
    monkeypatch.setattr(module.fcntl,'ioctl',ioctl)
    def attrs(fd): raise OSError('attributes failure')
    monkeypatch.setattr(module.termios,'tcgetattr',attrs)
    with pytest.raises(OSError): module.open_pico_transport(provider)
    assert len(opened)==1 and closed==[41]
