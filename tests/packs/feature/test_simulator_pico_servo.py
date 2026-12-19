"""Independent virtual plant -> real native Pico core -> V3 -> exact replay."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from rig import ROOT, resolved_config
from tools.navigation_simulator.pico_servo import PicoServoSink
from tools.navigation_simulator.runtime import Plant, VirtualMotorSink
from tools.navigation_simulator.scenario import World, builtin
from v3.capture import CaptureSink
from v3.capture_navigation import NavigationDecisionRecorder
from v3.composition.native_control import NativeControlComposition
from v3.layers.l11_servo_control import WheelServoConfig
from v3.replay import replay_capture


def plant(tmp_path, *, pico=True, observe=lambda *args: None, rolling=False):
    resolved=resolved_config()
    cfg=resolved.runtime.composition.live_control.control
    # These pure plant tests do not start ROS. The separate full simulator
    # integration exercises the active external robot_localization provider.
    cfg=replace(cfg,estimation=replace(cfg.estimation,local_provider='native',global_provider='native'))
    if pico:
        from v3.adapters.pico_drive import CLOCK_MAXIMUM_UNCERTAINTY_NS, DEADLINE_REACTION_GUARD_US
        cfg=replace(cfg,servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,
            100_000_000,require_mcu_feedback=True,
            minimum_lease_ns=resolved.runtime.tick_period_ns+CLOCK_MAXIMUM_UNCERTAINTY_NS+DEADLINE_REACTION_GUARD_US*1000))
    else:
        cfg=replace(cfg,servo_control=None)
    sink=PicoServoSink(ROOT,tmp_path,resolved) if pico else VirtualMotorSink()
    control=NativeControlComposition(sink,cfg)
    scene=builtin('room')
    if rolling:
        scene['lidar_scan_duration_s'] = .1
    value=Plant(scene,cfg,control,sink,tmp_path,1_000_000_000,observe,lambda *args:None,
        world=World(scene,resolved.lidar.safety_body_bounds_m),resolved=resolved,
        sender=SimpleNamespace(receive=lambda:()),
        receiver=SimpleNamespace(last_pose=None,last_scan_timing=None,error=None),
        lidar_ray_count=360,local_perception_config=resolved.runtime.sensor_inputs.inputs.lidar_source)
    return value,sink,control,cfg


def test_rolling_lidar_uses_completed_l3_odometry_and_preserves_physical_capture(tmp_path):
    records, raw_scans = [], []
    def observe(record, raw):
        records.append(record)
        if raw is not None:
            raw_scans.append(raw)
    p, sink, control, cfg = plant(tmp_path, observe=observe, rolling=True)
    capture = CaptureSink('rolling-pico', configuration={'production_control': cfg})
    try:
        for tick in range(90):
            if tick < 65:
                p.client.publish_teleop('sim.teleop', v_mps=.2, omega_rad_s=.8,
                    max_v_mps=.3, max_omega_rad_s=1., ttl_ns=200_000_000)
            else:
                p.client.publish_stop('sim.stop', ttl_ns=200_000_000)
            result = p.step(active=tick < 65)
            assert result.trace.fault_layer is None
            capture.write(records[-1])
        assert p.path_length > .05
        assert p.rolling_lidar.applied >= 15
        assert p.rolling_lidar.withheld >= 1  # No fabricated startup odometry.
        assert p.output == (0., 0.)
        assert all(r.scan_end_monotonic_ns-r.scan_start_monotonic_ns == 100_000_000 for r in raw_scans)
        assert all(r.raw_scan[0].measurement_monotonic_ns == r.scan_start_monotonic_ns
            and r.raw_scan[-1].measurement_monotonic_ns == r.scan_end_monotonic_ns for r in raw_scans)
        geometry = [s for r in records for s in r.inputs.raw_devices.samples if s.kind == 'lidar_local_points']
        assert geometry and all(s.captured_monotonic_ns <= r.inputs.context.monotonic_ns
            for r in records for s in r.inputs.raw_devices.samples if s.kind == 'lidar_local_points')
        assert all(s.captured_monotonic_ns == raw_scans[s.sequence-1].measurement_monotonic_ns for s in geometry)
        assert all(s.lidar_safety.timestamp_uncertainty_ns == 0
            for r in records for s in r.inputs.raw_devices.samples if s.kind == 'lidar_safety_clearance')
    finally:
        control.close()
        sink.close()
    path = capture.finalize('PASS', tmp_path / 'rolling.json')
    replay = replay_capture(path, project_root=ROOT)
    assert replay['status'] == 'MATCH', replay['diagnostics']


@pytest.mark.parametrize('pico,omega', ((False,0.),(True,0.),(True,.8),(True,-.8)))
def test_virtual_sensor_time_directional_safety_and_closed_loop_stop_replay(tmp_path, pico, omega):
    records=[]
    p,sink,control,cfg=plant(tmp_path,pico=pico,observe=lambda record,raw:records.append(record))
    capture=CaptureSink('virtual-drive',configuration={'production_control':cfg})
    decisions=NavigationDecisionRecorder()
    try:
        for tick in range(90):
            if tick < 65:
                p.client.publish_teleop('sim.teleop',v_mps=.2,omega_rad_s=omega,
                    max_v_mps=.3,max_omega_rad_s=1.,ttl_ns=200_000_000)
            else:
                p.client.publish_stop('sim.stop',ttl_ns=200_000_000)
            result=p.step(active=tick<65)
            assert result.trace.fault_layer is None
            decisions.observe(records[-1])
            capture.write(records[-1])
        assert p.path_length > .05
        assert p.output == (0.,0.)
        assert max(abs(p.left),abs(p.right)) < .005
        assert sink.write_count==90
        samples=[s for r in records for s in r.inputs.raw_devices.samples]
        timed=[s for s in samples if s.kind=='lidar_safety_clearance']
        assert timed and all(s.lidar_safety is not None for s in timed)
        assert all(s.lidar_safety.timestamp_uncertainty_ns==0 for s in timed)
        headings=[s for s in samples if s.kind=='ekf_heading']
        assert all(dict((f.key,f.value) for f in s.values)['sample_time_qualified'] for s in headings)
        if pico:
            wheels=[s.mcu_wheel for s in samples if s.kind=='wheel_velocity']
            assert wheels and all(m is not None for m in wheels)
            assert any(m.left_window_host_ns is not None and m.left_count>0 for m in wheels)
            assert any(m.left_output_ppm>0 and m.applied_sequence>0 for m in wheels)
            assert all(m.latest_capture_ns<=m.receipt_ns for m in wheels)
            finals=[r.result.final_actuation for r in records if r.result.final_actuation.enabled]
            assert any(m.state==1 for m in wheels)  # Owner's zero-only ARM stage.
            assert all(f.left_output is None and f.right_output is None for f in finals)
    finally:
        control.close()
        if pico: sink.close()
    path=capture.finalize('PASS',tmp_path/'capture.json')
    replay=replay_capture(path,project_root=ROOT)
    assert replay['status']=='MATCH',replay['diagnostics']
    assert replay['determinism']['repeated_trace_match']


def test_source_expiry_between_ticks_uses_early_stop_without_hiding_real_lease_fault(tmp_path):
    p, sink, control, _ = plant(tmp_path)
    stopped = moving = 0
    try:
        for tick in range(90):
            if tick % 6 == 0:
                # TTL ends halfway between two control decisions. Refresh only
                # after that expiry; neither the host nor the MCU renews it.
                p.client.publish_teleop('sim.teleop', v_mps=.2, omega_rad_s=0.,
                    max_v_mps=.3, max_omega_rad_s=1., ttl_ns=110_000_000)
            result = p.step(active=True)
            assert result.trace.fault_layer is None
            assert sink.owner.session.device_fault in (0, 1)
            stopped += not result.final_actuation.enabled
            moving += max(sink.applied_output) > 0
        assert stopped > 5 and moving > 5
    finally:
        control.close()
        sink.close()


def test_native_pico_lease_expiry_stops_without_new_host_decisions_and_never_rearms(tmp_path):
    p,sink,control,_=plant(tmp_path)
    try:
        for _ in range(20):
            p.client.publish_teleop('sim.teleop',v_mps=.2,omega_rad_s=0.,
                max_v_mps=.3,max_omega_rad_s=1.,ttl_ns=200_000_000)
            result=p.step(active=True)
            assert result.trace.fault_layer is None
        assert max(sink.applied_output)>0
        writes=sink.write_count
        # Firmware + independent plant continue, while V3 no longer ticks.
        for _ in range(12):
            p._advance()
        assert sink.write_count==writes
        assert sink.applied_output==(0.,0.)
        assert sink.owner.session.state==3 and sink.owner.session.device_fault==2
        for _ in range(10): p._advance()
        assert sink.applied_output==(0.,0.) and sink.owner.session.state==3
    finally:
        control.close()
        sink.close()


def test_lidar_delay_retains_original_directional_time_and_cannot_refresh_motion(tmp_path):
    p,sink,control,_=plant(tmp_path,pico=False)
    try:
        p.step()  # Establish the ordinary undelayed startup evidence first.
        p.delay_s=.4
        initial=None
        for tick in range(45):
            p.client.publish_teleop('sim.teleop',v_mps=.2,omega_rad_s=0.,
                max_v_mps=.3,max_omega_rad_s=1.,ttl_ns=200_000_000)
            result=p.step(active=True)
            if p.latest_lidar:
                safety=next(s for s in p.latest_lidar if s.kind=='lidar_safety_clearance')
                if tick>=25:
                    initial=initial or safety
                    assert safety.lidar_safety.scan_end_ns <= p.now_ns-400_000_000
            if tick>=25: assert p.output==(0.,0.)
        assert initial is not None
    finally:
        control.close()


def test_pico_lidar_dropout_holds_arm_until_safe_and_resumes_only_with_fresh_evidence(tmp_path):
    records = []
    p, sink, control, cfg = plant(tmp_path, observe=lambda record, raw: records.append(record))
    capture = CaptureSink('pico-lidar-hold', configuration={'production_control': cfg})
    before = after = None
    try:
        for tick in range(145):
            p.faults = {'lidar_drop'} if 35 <= tick < 95 else set()
            p.client.publish_teleop('sim.teleop', v_mps=.2, omega_rad_s=0.,
                max_v_mps=.3, max_omega_rad_s=1., ttl_ns=200_000_000)
            result = p.step(active=True)
            assert result.trace.fault_layer is None
            assert sink.owner.session.device_fault in (0, 1)
            if tick == 34:
                before = p.x
            if 55 <= tick < 95:
                assert not result.final_actuation.enabled
                assert sink.applied_output == (0., 0.)
                assert sink.owner.session.state == 3
            if tick == 95:
                after = p.x
            capture.write(records[-1])
        assert before > .02 and p.x - after > .04
    finally:
        control.close()
        sink.close()
    path = capture.finalize('PASS', tmp_path / 'dropout.json')
    replay = replay_capture(path, project_root=ROOT)
    assert replay['status'] == 'MATCH', replay['diagnostics']
