"""Full V3 MCU input/servo permission path and deterministic offline replay."""
from dataclasses import replace
import json

import pytest

from rig import ROOT
from test_nav2_control_integration import _config, _inputs, _guidance
from test_pico_encoder_boundary import encoder_config, feedback
from v3.adapters.pico_encoder import PicoEncoderSource
from v3.capture import CaptureSink, payload_sha256
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import NativeControlComposition
from v3.contracts import LifecycleState
from v3.execution import ExecutionRecord
from v3.layers.l11_servo_control import WheelServoConfig
from v3.replay import replay_capture


def measurement(tick, *, state=1, fault=0, confirmed=True, baseline=True, epoch=4):
    # Nav2 fixture ticks close at1s+20ms*tick; acquisition precedes them by2ms.
    o = feedback(tick, state=state, fault=fault, arm_epoch=epoch)
    f = o.feedback
    f = replace(f, **{name:getattr(f,name)-2000 for name in (
        'capture_us','left_edge_us','right_edge_us','left_window_start_us',
        'left_window_end_us','right_window_start_us','right_window_end_us')})
    return replace(o, feedback=f, receipt_ns=o.receipt_ns-2_000_000,
        earliest_capture_ns=o.earliest_capture_ns-2_000_000,
        latest_capture_ns=o.latest_capture_ns-2_000_000,
        config_confirmed=confirmed, post_commit_baseline=baseline)


def inputs_from_source(cfg,tick,guidance,src,*,obstacle=False):
    inputs=_inputs(cfg,tick,guidance,obstacle=obstacle)
    snapshot=src.read(inputs.context)
    samples=tuple(s for s in inputs.raw_devices.samples if s.kind!='wheel_velocity')+snapshot.samples
    health=tuple(snapshot.health if h.device_id==src.device_id else h for h in inputs.raw_devices.device_health)
    return replace(inputs,raw_devices=replace(inputs.raw_devices,samples=samples,device_health=health))


@pytest.mark.parametrize('scenario',('startup_stop_clear_arm','lease_fault','feedback_loss','duplicate_feedback'))
def test_full_native_mcu_feedback_motion_permit_count_lineage_checkpoint_and_replay(tmp_path,scenario):
    cfg=_config()
    cfg=replace(cfg,servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,
        100_000_000,require_mcu_feedback=True))
    cache=[measurement(0,state=0,epoch=2)]
    src=PicoEncoderSource(replace(encoder_config(),device_id='WHEEL_ENCODERS'),lambda now:cache[0])
    writer=OfflineMotorSink()
    control=NativeControlComposition(writer,cfg)
    sink=CaptureSink('pico-full-native-feedback',configuration={'production_control':cfg})
    guidance=restored=None
    moving=0
    arm_permits=0
    last_feedback=None
    try:
        for tick in range(13):
            if tick==0: cache[0]=measurement(tick,state=0,epoch=2)
            elif tick==1: cache[0]=measurement(tick,state=3,fault=1,confirmed=False,baseline=False,epoch=3)
            elif tick==2: cache[0]=measurement(tick,state=0,confirmed=False,baseline=False)
            elif tick==3: cache[0]=measurement(tick,state=0,baseline=False)
            elif tick==8: cache[0]=measurement(tick,state=3,fault=1,confirmed=False,baseline=False,epoch=5)
            else: cache[0]=measurement(tick,epoch=5 if tick>=8 else 4)
            if scenario=='lease_fault' and tick>=6:
                cache[0]=measurement(tick,state=3,fault=2,confirmed=False,baseline=False,epoch=5)
            elif scenario=='feedback_loss' and tick>=6:
                cache[0]=None
            elif scenario=='duplicate_feedback' and tick>=6:
                cache[0]=last_feedback
            if cache[0] is not None: last_feedback=cache[0]
            inputs=control.close_inputs(inputs_from_source(cfg,tick,guidance,src,obstacle=tick==7))
            result=control.run_tick(inputs)
            if restored is not None:
                assert restored.run_tick(inputs)==result
            layers={row.layer:row.output for row in result.trace.layers}
            final=result.final_actuation
            assert result.trace.fault_layer is None
            if tick==0:
                guidance=_guidance(control._navigation.pending_navigation_request)
            wheel=[o for o in layers['L2'].accepted if o.kind=='wheel_velocity']
            if wheel:
                m=wheel[0].mcu_wheel
                assert m is not None and m.capture_us*1000!=inputs.context.monotonic_ns
                assert m.earliest_capture_ns==wheel[0].captured_monotonic_ns
                assert layers['L3'].localization_quality.generation==0  # Permission epoch is not a count reset.
            if tick in (1,2,3) and final.enabled:
                target=final.wheel_servo
                assert not target.arm_zero
                assert (target.left_mps, target.right_mps) == (layers['L10'].left_mps, layers['L10'].right_mps)
                arm_permits+=1
            if final.enabled and final.wheel_servo is not None:
                target=final.wheel_servo
                moving+=bool(target.left_mps or target.right_mps)
                assert target.motion_validity==layers['L8'].motion_validity==layers['L9'].motion_validity==layers['L10'].motion_validity
                assert target.valid_until_ns<=target.motion_validity.valid_until_ns
                m=layers['L2'].mcu_feedback[0].mcu_wheel
                permit=target.mcu_permit
                assert (permit.boot_id,permit.session_id,permit.arm_epoch,permit.config_revision,permit.config_crc32)==(m.boot_id,m.session_id,m.arm_epoch,m.config_revision,m.config_crc32)
            if (tick==7 or tick>=10 or (scenario=='feedback_loss' and tick>=6)
                    or (scenario=='duplicate_feedback' and tick>=6 and not layers['L2'].mcu_feedback)):
                assert not final.enabled
                assert final.wheel_servo is None
                assert final.left_output==final.right_output==0.
            sink.write(ExecutionRecord(inputs,result))
            if tick==5:
                restored=NativeControlComposition(OfflineMotorSink(),cfg)
                restored.restore(control.checkpoint())
        assert moving>0 and arm_permits>0 and len(writer.writes)==13
    finally:
        control.close()
        if restored is not None: restored.close()
        src.close()
    capture=sink.finalize('PASS',tmp_path/(scenario+'.json'))
    replay=replay_capture(capture,project_root=ROOT)
    assert replay['status']=='MATCH',replay['diagnostics']
    assert replay['determinism']['repeated_trace_match']
    # Captured typed MCU identity/time is part of replay evidence. Altering
    # expected provenance cannot be masked by the current owner or clock.
    payload=json.loads(capture.read_text())
    row=next(t for t in payload['ticks'] if t['expected']['layers']['L11'].get('wheel_servo'))
    row['expected']['layers']['L11']['wheel_servo']['mcu_permit']['arm_epoch']+=1
    payload['capture_sha256']=payload_sha256(payload)
    bad=tmp_path/(scenario+'-altered-lineage.json')
    bad.write_text(json.dumps(payload))
    assert replay_capture(bad,project_root=ROOT)['status']!='MATCH'


@pytest.mark.parametrize('lifecycle',(LifecycleState.IDLE,LifecycleState.BOOTING,LifecycleState.ACTIVE))
def test_canonical_motion_permit_requires_l12_active_lifecycle(lifecycle):
    cfg=_config()
    cfg=replace(cfg,servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,
        100_000_000,require_mcu_feedback=True))
    cache=[measurement(0,state=0)]
    src=PicoEncoderSource(replace(encoder_config(),device_id='WHEEL_ENCODERS'),lambda now:cache[0])
    control=NativeControlComposition(OfflineMotorSink(),cfg)
    try:
        control.run_tick(inputs_from_source(cfg,0,None,src))
        guidance=_guidance(control._navigation.pending_navigation_request)
        cache[0]=measurement(1,state=3,fault=1,confirmed=False,baseline=False,epoch=5)
        inputs=replace(inputs_from_source(cfg,1,guidance,src),lifecycle=lifecycle)
        result=control.run_tick(inputs)
        layers={row.layer:row.output for row in result.trace.layers}
        request=layers['L11'].wheel_servo
        assert not request.arm_zero
        assert (request.left_mps, request.right_mps) == (layers['L10'].left_mps, layers['L10'].right_mps)
        if lifecycle is LifecycleState.ACTIVE:
            assert result.final_actuation.enabled
            assert result.final_actuation.wheel_servo == request
        else:
            assert not result.final_actuation.enabled
            assert result.final_actuation.wheel_servo is None
    finally:
        control.close()
        src.close()


def test_l11_independently_rejects_mcu_measurement_older_than_servo_budget():
    cfg=_config()
    cfg=replace(cfg,servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,
        100_000_000,require_mcu_feedback=True,maximum_feedback_age_ns=1_000_000))
    cache=[measurement(0)]
    src=PicoEncoderSource(replace(encoder_config(),device_id='WHEEL_ENCODERS'),lambda now:cache[0])
    control=NativeControlComposition(OfflineMotorSink(),cfg)
    try:
        control.run_tick(inputs_from_source(cfg,0,None,src))
        guidance=_guidance(control._navigation.pending_navigation_request)
        cache[0]=measurement(1)
        result=control.run_tick(inputs_from_source(cfg,1,guidance,src))
        layers={row.layer:row.output for row in result.trace.layers}
        assert any(o.mcu_wheel is not None for o in layers['L2'].accepted)
        assert layers['L11'].motion_revoked
        assert not result.final_actuation.enabled and result.final_actuation.wheel_servo is None
    finally:
        control.close()
        src.close()
