"""Canonical servo units/validity/safety and the real motor-disabled C core."""
from dataclasses import replace
import ctypes
import struct

import pytest

from rig import healthy_localization, resolved_config
from test_pico_drive_control import pair, config, native
from v3.adapters.motor_pwm import plan_final_actuation
from v3.adapters.pico_drive import Kind, MappingUnavailable, ProtocolFault, encode_frame, decode_frame
from v3.capture_encoding import encode_value
from v3.contracts import (
    ActuatorRequest, AdmittedFrame, ContractValidationError, DataField, DeviceHealth,
    DeviceHealthState, DeviceSample, FinalActuation, LifecycleState, MotionIntent,
    MotionValidity, RobotEstimate, SafetyDecision, TickContext, WheelServoTarget,
    WheelVelocitySetpoint, MissionConstraints,
)
from v3.layers.l9_operational_constraints import OperationalConstraintLayer
from v3.layers.l10_chassis_control import DifferentialDriveKinematics
from v3.layers.l11_servo_control import WheelServoConfig, WheelServoController
from v3.layers.l12_safety_final import FinalSafetyGate, MotorWriteError
from v3.composition.full_fake import OfflineMotorSink
from v3.replay import _decode_production_value


@pytest.fixture
def servo():
    production = resolved_config().runtime.composition.live_control.control
    return WheelServoController(WheelServoConfig(production.operational_constraints.wheel_limits,100_000_000))


def wheels(now=1_000_000_000, *, left=.2, right=.2, expiry=1_180_000_000, transition=None):
    ctx = TickContext((now-1_000_000_000)//20_000_000,now)
    validity = MotionValidity(TickContext(0,1_000_000_000),expiry,'R2B4_ODOM_LOCAL','VELOCITY')
    return WheelVelocitySetpoint(ctx,left,right,transition,motion_validity=validity)


def request(servo, w):
    return servo(w,AdmittedFrame(w.context,(),()))


def test_original_authority_survives_l9_l10_and_target_lease_is_only_narrowed(servo):
    production = resolved_config().runtime.composition.live_control.control
    constraint = OperationalConstraintLayer(production.operational_constraints)
    kinematics = DifferentialDriveKinematics(production.chassis_control)
    validity = wheels().motion_validity
    for tick in range(8):
        ctx = TickContext(tick,1_000_000_000+tick*20_000_000)
        motion = MotionIntent(ctx,.2,0.,20_000_000,MissionConstraints(.45,2.,.3,.05,.1),motion_validity=validity)
        estimate = RobotEstimate(ctx,'R2B4_ODOM_LOCAL',0.,0.,0.,.2,0.,tuple(0. for _ in range(25)),
            localization_quality=healthy_localization())
        bounded = constraint.evaluate(motion,estimate)
        w = kinematics(bounded)
        assert bounded.motion_validity is w.motion_validity is validity
        target = request(servo,w).wheel_servo
        assert target is not None
        assert target.motion_validity is validity
        assert target.valid_until_ns == min(validity.valid_until_ns,ctx.monotonic_ns+100_000_000)
        assert target.issued_monotonic_ns == ctx.monotonic_ns


@pytest.mark.parametrize('why',('expired','revoked','subfloor_without_transition'))
def test_revoked_or_expired_authority_produces_one_disabled_final(servo,why):
    w = wheels()
    if why == 'expired': w = wheels(now=1_180_000_000)
    elif why == 'revoked': w = replace(w,left_mps=0.,right_mps=0.,motion_revoked=True)
    else:
        # Explicit historical positive-floor policy; live zero-floor targets
        # no longer need a transition permit.
        servo = WheelServoController(replace(servo._config,
            wheel_limits=replace(servo._config.wheel_limits, minimum_mps=.15, target_minimum_mps=.19)))
        w = replace(w,left_mps=.01)
    out = request(servo,w)
    sink = OfflineMotorSink()
    final = FinalSafetyGate(sink,servo_targets=True).finalize(w.context,out,(),LifecycleState.ACTIVE,None)
    assert len(sink.writes) == 1
    assert not final.enabled and final.wheel_servo is None
    assert final.left_output == final.right_output == 0.


@pytest.mark.parametrize('field,value',(('motion_validity',None),('left_mps',.9)))
def test_servo_does_not_invent_missing_authority_or_exceed_wheel_envelope(servo,field,value):
    with pytest.raises(ValueError): request(servo,replace(wheels(),**{field:value}))


def test_subfloor_transition_is_original_absolute_bound_not_a_new_lease(servo):
    expiry = 1_080_000_000
    for now in (1_000_000_000,1_020_000_000,1_060_000_000):
        target = request(servo,wheels(now,left=.03,transition=expiry)).wheel_servo
        assert target.valid_until_ns == target.velocity_transition_until_ns == expiry
    assert request(servo,wheels(expiry,left=.03,transition=expiry)).motion_revoked


@pytest.mark.parametrize('remaining', (23_199_999, 23_200_000, 23_200_001))
def test_short_original_authority_stops_before_next_tick_and_keeps_original_deadline(remaining):
    config = resolved_config().runtime.composition.live_control.control
    servo = WheelServoController(WheelServoConfig(config.operational_constraints.wheel_limits,
        100_000_000, minimum_lease_ns=23_200_000))
    w = wheels(expiry=1_000_000_000+remaining)
    output = request(servo, w)
    assert output.motion_revoked is (remaining <= 23_200_000)
    if not output.motion_revoked:
        assert output.wheel_servo.valid_until_ns == w.motion_validity.valid_until_ns


@pytest.mark.parametrize('bound', ('source','transition','maximum_lease'))
def test_earliest_deadline_enforces_the_servo_reserve(bound):
    config=resolved_config().runtime.composition.live_control.control
    limit=23_200_000
    maximum=limit if bound=='maximum_lease' else 100_000_000
    # A configured minimum must fit the maximum lease. The equality case is
    # exercised by source/transition; maximum lease remains strictly larger.
    if bound=='maximum_lease':
        with pytest.raises(ValueError,match='minimum lease'):
            WheelServoConfig(config.operational_constraints.wheel_limits,maximum,minimum_lease_ns=limit)
        return
    servo=WheelServoController(WheelServoConfig(config.operational_constraints.wheel_limits,maximum,minimum_lease_ns=limit))
    w=wheels(expiry=1_000_000_000+limit if bound=='source' else 1_180_000_000,
        transition=1_000_000_000+limit if bound=='transition' else None)
    assert request(servo,w).motion_revoked


@pytest.mark.parametrize('kind',('request','final','disabled_final'))
def test_servo_and_normalized_units_are_mutually_exclusive(servo,kind):
    out = request(servo,wheels())
    with pytest.raises(ContractValidationError):
        if kind == 'request': replace(out,left_normalized=.2)
        elif kind == 'final': FinalActuation(wheels().context,.2,0.,True,SafetyDecision.ALLOW,'CLEAR',wheel_servo=out.wheel_servo)
        else: FinalActuation(wheels().context,None,None,False,SafetyDecision.STOP,'STOP','STOP',out.wheel_servo)


def test_servo_payload_roundtrip_and_duty_writer_rejects_before_any_conversion(servo):
    w = wheels()
    sink = OfflineMotorSink()
    final = FinalSafetyGate(sink,servo_targets=True).finalize(w.context,request(servo,w),(),LifecycleState.ACTIVE,None)
    assert _decode_production_value(encode_value(final),FinalActuation,'final') == final
    physical = resolved_config().runtime.composition.motor_output
    with pytest.raises(ValueError,match='duty writer'):
        plan_final_actuation(physical.left,physical.right,final)
    assert final.left_output is final.right_output is None


@pytest.mark.parametrize('case,reason',(
    ('missing','LIDAR_SAFETY_MISSING'),('obstacle','LIDAR_CLEARANCE_LOW'),
    ('stale','LIDAR_SAFETY_STALE'),('unobserved','LIDAR_SAFETY_UNOBSERVED'),
    ('mismatch','SERVO_SETPOINT_MISMATCH'),('clear',None),
))
@pytest.mark.parametrize('arm_zero', (False, True))
def test_l12_uses_servo_mps_for_lidar_safety_and_performs_one_write(servo,case,reason,arm_zero):
    w = wheels(left=.03,right=.08,transition=1_080_000_000)
    out = request(servo,w)
    if arm_zero:
        out = replace(out, wheel_servo=replace(out.wheel_servo, left_mps=0., right_mps=0., arm_zero=True))
    cfg = resolved_config().runtime.composition.live_control.control.lidar_safety
    # These cases exercise the legacy scalar reasons. The directional safety
    # suite separately covers typed time/coverage in both actuator modes.
    cfg = replace(cfg, directional_policy=None)
    values = {'age_ns':0,'clearance_basis':cfg.clearance_basis}
    for sector in ('front','rear','left','right'):
        values[sector+'_observation_count'] = 10
        values[sector+'_clearance_m'] = 2.
    if case == 'obstacle': values['rear_clearance_m'] = 0.
    if case == 'unobserved': values['left_observation_count'] = 0
    sample = DeviceSample(cfg.device_id,'lidar_safety_clearance',1,w.context.monotonic_ns,
        tuple(DataField(k,v) for k,v in values.items()))
    if case == 'stale': sample = replace(sample,captured_monotonic_ns=w.context.monotonic_ns-cfg.maximum_sample_age_ns-1)
    samples = () if case == 'missing' else (sample,)
    supplied = replace(w,motion_validity=replace(w.motion_validity, scope='OTHER')) if case == 'mismatch' else w
    sink = OfflineMotorSink()
    final = FinalSafetyGate(sink,cfg,servo_targets=True).finalize(
        w.context,out,(),LifecycleState.ACTIVE,None,samples,supplied)
    assert len(sink.writes) == 1
    assert final.reason == reason
    assert final.enabled == (reason is None)
    assert (final.wheel_servo is not None) == final.enabled


def test_servo_mode_mismatch_and_writer_exception_are_fail_closed_without_retry(servo):
    w, sink = wheels(), OfflineMotorSink()
    gate = FinalSafetyGate(sink)
    final = gate.finalize(w.context,request(servo,w),(),LifecycleState.ACTIVE,None)
    assert not final.enabled and final.reason == 'ACTUATOR_MODE_MISMATCH' and len(sink.writes)==1
    failing = OfflineMotorSink(fail_ticks=frozenset({w.context.tick_id}))
    gate = FinalSafetyGate(failing,servo_targets=True)
    with pytest.raises(MotorWriteError): gate.finalize(w.context,request(servo,w),(),LifecycleState.ACTIVE,None)
    assert gate.fault_latched and len(failing.writes) == 1


def test_canonical_l12_target_reaches_real_c_core_and_transition_expires(pair,servo):
    p,s = pair,pair.session
    p.configure(); p.exchange(p.timed())
    w = wheels(p.now,left=.03,right=-.04,expiry=p.now+100_000_000,transition=p.now+8_000_000)
    out = request(servo,w)
    final = FinalSafetyGate(OfflineMotorSink(),servo_targets=True).finalize(w.context,out,(),LifecycleState.ACTIVE,None)
    q = s.final_request(final,now_ns=p.now)
    assert len(q.payload)==64
    assert struct.unpack_from('<Q',q.payload,40)[0] <= struct.unpack_from('<Q',q.payload,56)[0]
    p.exchange(q); p.step()
    assert p.lib.r2_control_fixture_output(0)>0 and p.lib.r2_control_fixture_output(1)<0
    for _ in range(8): p.step()
    assert p.lib.r2_control_fixture_output(0)==p.lib.r2_control_fixture_output(1)==0
    assert s.state==3 and not s.config_confirmed


@pytest.mark.parametrize('failure',('absent','expired','too_short'))
def test_c_core_rejects_unbounded_subfloor_pair_even_if_host_is_bypassed(pair,failure):
    p,s=pair,pair.session
    from test_pico_drive_config import mutate
    p.config = mutate(p.config, 80, '<d', .15)
    p.configure(); p.exchange(p.timed())
    p.exchange(p.timed(Kind.GOAL)); p.step()
    assert p.lib.r2_control_fixture_output(0)>0
    applied_sequence=s.feedback.applied_sequence
    q=s.goal_request(.2,.2,issued_ns=p.now,expires_ns=p.now+20_000_000,now_ns=p.now)
    data=q.payload[:48]+struct.pack('<ii',30000,200000)
    if failure!='absent': data+=struct.pack('<Q',p.now//1000 if failure=='expired' else p.now//1000+5000)
    q=replace(q,payload=data)
    out,wire=ctypes.create_string_buffer(254),encode_frame(q)
    length=p.lib.r2_control_fixture_feed(wire,len(wire),p.now//1000,p.now//1000,out)
    assert struct.unpack_from('<I',decode_frame(out.raw[:length]).payload,24)[0]!=0
    assert p.lib.r2_control_fixture_output(0)==p.lib.r2_control_fixture_output(1)==0
    assert struct.unpack_from('<Q',p.feedback().payload,24)[0]==applied_sequence


def test_l12_stop_converts_to_explicit_stop_without_automatic_arm(pair):
    p,s=pair,pair.session
    p.configure()
    stop=FinalActuation(wheels(p.now).context,0.,0.,False,SafetyDecision.STOP,'STOP','TEST_STOP')
    p.exchange(s.final_request(stop,now_ns=p.now))
    assert s.state==3 and not s.config_confirmed


@pytest.mark.parametrize('servo_mode',(False,True))
def test_full_v3_nav2_chain_checkpoint_and_exact_replay_preserve_source_validity(tmp_path,servo_mode):
    import json
    from rig import ROOT
    from test_nav2_control_integration import _config, _inputs, _guidance
    from v3.capture import CaptureSink, payload_sha256
    from v3.composition.native_control import NativeControlComposition
    from v3.execution import ExecutionRecord
    from v3.replay import replay_capture
    cfg=_config()
    if servo_mode:
        cfg=replace(cfg,servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,100_000_000))
    writer=OfflineMotorSink()
    control=NativeControlComposition(writer,cfg)
    sink=CaptureSink('servo-native-output',configuration={'production_control':cfg})
    guidance=restored=None
    moving=0
    for tick in range(13):
        inputs=_inputs(cfg,tick,guidance,obstacle=tick==7)
        result=control.run_tick(control.close_inputs(inputs))
        if restored is not None: assert restored.run_tick(inputs)==result
        layers={row.layer:row.output for row in result.trace.layers}
        final=result.final_actuation
        if final.enabled:
            if servo_mode:
                target=final.wheel_servo
                assert target is not None
                assert target.motion_validity==layers['L8'].motion_validity==layers['L9'].motion_validity==layers['L10'].motion_validity
                assert target.valid_until_ns<=guidance.valid_until_ns-1
                moving+=bool(target.left_mps or target.right_mps)
            else: moving+=bool(final.left_output or final.right_output)
        if tick==0: guidance=_guidance(control._navigation.pending_navigation_request)
        if tick==7 or tick>=10:
            assert not final.enabled or (final.left_output==final.right_output==0.)
        sink.write(ExecutionRecord(inputs,result))
        if tick==5:
            restored=NativeControlComposition(OfflineMotorSink(),cfg)
            restored.restore(control.checkpoint())
    control.close(); restored.close()
    assert moving>0 and len(writer.writes)==13
    capture=sink.finalize('PASS',tmp_path/'servo.json')
    replay=replay_capture(capture,project_root=ROOT)
    assert replay['status']=='MATCH',replay['diagnostics']
    assert replay['determinism']['repeated_trace_match']
    if not servo_mode:
        payload=json.loads(capture.read_text())
        for tick in payload['ticks']:
            for layer in ('L9','L10'): tick['expected']['layers'][layer].pop('motion_validity',None)
        payload['capture_sha256']=payload_sha256(payload)
        old=tmp_path/'historical-duty.json'; old.write_text(json.dumps(payload))
        legacy=replay_capture(old,project_root=ROOT)
        assert legacy['status']=='MATCH',legacy['diagnostics']
        # An incorrect recorded source expiry must still diverge. Migration
        # must not copy current execution into historical expected outputs.
        moving_tick=next(t for t in payload['ticks'] if t['expected']['layers']['L8'].get('motion_validity'))
        moving_tick['expected']['layers']['L8']['motion_validity']['valid_until_ns']-=1
        payload['capture_sha256']=payload_sha256(payload)
        bad=tmp_path/'changed-authority.json'; bad.write_text(json.dumps(payload))
        mismatch=replay_capture(bad,project_root=ROOT)
        assert mismatch['status']!='MATCH'
    else:
        # Servo evidence cannot use the historical duty-field migration.
        payload=json.loads(capture.read_text())
        moving_tick=next(t for t in payload['ticks'] if t['expected']['layers']['L11'].get('wheel_servo'))
        moving_tick['expected']['layers']['L10'].pop('motion_validity')
        payload['capture_sha256']=payload_sha256(payload)
        bad=tmp_path/'incomplete-servo.json'; bad.write_text(json.dumps(payload))
        assert replay_capture(bad,project_root=ROOT)['status']!='MATCH'


@pytest.mark.parametrize('resident',(False,True))
def test_physical_gpio_composition_rejects_servo_before_device_construction(resident):
    from v3.adapters.gpio_motor import GpioMotorFrameSinkConfig
    from v3.composition.resident_physical_control import ResidentPhysicalControlConfig
    from v3.composition.bounded_physical_control import BoundedPhysicalControlConfig
    from v3.composition.resident_live_control import ResidentLiveControlConfig
    from v3.composition.bounded_live_control import BoundedLiveControlConfig
    from v3.adapters.bounded_command import BoundedTeleopProfile
    physical=resolved_config().runtime.composition
    control=physical.live_control.control
    servo=replace(control,servo_control=WheelServoConfig(control.operational_constraints.wheel_limits,100_000_000))
    if resident:
        live=ResidentLiveControlConfig(servo)
        cls=ResidentPhysicalControlConfig
    else:
        live=BoundedLiveControlConfig(BoundedTeleopProfile('offline',1,1,.2,0.,.45,1.4),servo)
        cls=BoundedPhysicalControlConfig
    with pytest.raises(ValueError,match='GPIO physical composition'):
        cls(live,GpioMotorFrameSinkConfig(physical.motor_output.left,physical.motor_output.right))


def test_active_config_cannot_enable_servo_without_a_paired_provider():
    import json
    from rig import ROOT
    from v3.config import ConfigResolver
    h,p,s,c=(json.loads((ROOT/'conf'/name).read_text()) for name in
              ('hardver.json','fizika.json','speed_map.json','vezerles.json'))
    c['layers']['servo_control']={'maximum_lease_ns':100_000_000}
    with pytest.raises(ValueError,match='unknown=.*servo_control'):
        ConfigResolver.from_documents(h,p,s,c)


@pytest.mark.parametrize('field',('validity','transition','revocation','context'))
def test_l12_compares_servo_authority_even_when_speeds_are_equal(servo,field):
    w=wheels(left=0.,right=0.) if field=='revocation' else wheels()
    out=request(servo,w)
    if field=='validity': supplied=replace(w,motion_validity=replace(w.motion_validity,valid_until_ns=w.motion_validity.valid_until_ns-1))
    elif field=='transition': supplied=replace(w,velocity_transition_until_ns=w.context.monotonic_ns+50_000_000)
    elif field=='revocation': supplied=replace(w,motion_revoked=True)
    else: supplied=replace(w,context=replace(w.context,tick_id=w.context.tick_id+1))
    sink=OfflineMotorSink()
    final=FinalSafetyGate(sink,servo_targets=True).finalize(w.context,out,(),LifecycleState.ACTIVE,None,wheel_setpoint=supplied)
    assert final.reason=='SERVO_SETPOINT_MISMATCH' and not final.enabled
    assert len(sink.writes)==1 and final.left_output==final.right_output==0.


def test_one_stationary_wheel_needs_no_subfloor_permit(pair,servo):
    p,s=pair,pair.session
    p.configure(); p.exchange(p.timed())
    w=wheels(p.now,left=0.,right=.2)
    final=FinalSafetyGate(OfflineMotorSink(),servo_targets=True).finalize(w.context,request(servo,w),(),LifecycleState.ACTIVE,None)
    assert final.wheel_servo.velocity_transition_until_ns is None
    p.exchange(s.final_request(final,now_ns=p.now)); p.step()
    assert p.lib.r2_control_fixture_output(0)==0. and p.lib.r2_control_fixture_output(1)>0.
