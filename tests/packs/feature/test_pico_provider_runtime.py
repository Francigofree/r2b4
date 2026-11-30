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
    assert resolved_config().runtime.composition.live_control.control.servo_control is None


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
    assert s.state==3 and s.device_fault==2
    cycle(p,pump,5)
    assert s.state==3  # Telemetry is not a recovery permission.


def test_stop_dominates_old_positive_work_and_clear_needs_new_zero_permit(pair):
    p=pair; pump,s,stream=setup_pump(p)
    cycle(p,pump,70)
    old=final(p)
    pump.restrict(1)
    # Previous-generation commands cannot enter through the process boundary;
    # the pump independently discards work on a new restrictive generation.
    cycle(p,pump,12)
    assert s.state==3 and not s.config_confirmed
    cycle(p,pump,8)
    assert s.state==3
    pump.submit(final(p,arm=True),1)
    for _ in range(35):
        cycle(p,pump)
        if s.state==1 and s.pending is None: break
    assert s.state==1 and s.config_confirmed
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
