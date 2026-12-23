"""Motorless canonical Nav2 proposal → V3 execution and native replay evidence."""
from dataclasses import replace

import pytest

from rig import ROOT, healthy_localization, lidar_safety_sample, resolved_config
from v3.capture import CaptureSink
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import NativeControlComposition
from v3.contracts import (CommandMode, CommandRequest, DataField, DeviceHealth,
    DeviceHealthState, DeviceSample, GLOBAL_FRAME_ID, LifecycleState, LOCAL_FRAME_ID,
    MissionLifecycle, NavigationStatus, Pose2D, QualityState, RawDeviceBatch, RobotEstimate, SafetyDecision,
    TickContext, VelocitySource, Waypoint, WorldSnapshot)
from v3.contracts.navigation import (Nav2NavigationInput, Nav2NavigationStatus,
    Nav2NavigationRequest, Nav2VelocityGuidance)
from v3.layers._l6_nav2 import Nav2GuidanceState, accept_nav2_guidance
from v3.engine import TickInputs
from v3.execution import ExecutionRecord
from v3.layers.l4_world_model import ShadowWorldModel
from v3.layers.l5_command_mission import MissionManager
from v3.layers.l6_navigation import TrajectoryNavigator, TrajectoryRolloutComputer
from v3.replay import replay_capture


def _config():
    config = resolved_config().runtime.composition.live_control.control
    # This fixture supplies legacy wheel samples and checks normalized output.
    # Its actuator mode must not follow the host's physical provider selection;
    # typed MCU/servo input and replay have their own Pico integration cases.
    return replace(config, servo_control=None, navigation=replace(config.navigation,
        global_planner_enabled=False, full_nav2_enabled=True))


def _inputs(config, tick, guidance=None, *, command_id="nav", mode=CommandMode.NAVIGATE,
            target_x=1., obstacle=False):
    context = TickContext(tick, 1_000_000_000 + tick * 20_000_000)

    def sample(device, kind, **values):
        return DeviceSample(device, kind, tick, context.monotonic_ns,
            tuple(DataField(key, value) for key, value in values.items()))

    samples = (
        sample("WHEEL_ENCODERS", "wheel_velocity", left_mps=0., right_mps=0., trust=1.,
            raw_left_distance_m=0., raw_right_distance_m=0.,
            left_counter_running=True, right_counter_running=True),
        sample("BNO055_IMU", "ekf_heading", yaw_rad=0., omega_rad_s=0.,
            confidence=1., omega_confidence=1.),
        sample("RPLIDAR_C1", "lidar_health", point_count=1, age_ns=0),
        sample("RPLIDAR_C1", "lidar_pose", frame_id=GLOBAL_FRAME_ID,
            x_m=0., y_m=0., yaw_rad=0., confidence=1., r_scale=1.,
            **(dict(global_provider="slam_toolbox", slam_session_id=1,
                slam_bridge_generation=1, slam_generation=0,
                variance_x_m2=.01, variance_y_m2=.01, variance_yaw_rad2=.01)
               if config.estimation.global_provider == "slam_toolbox" else {})),
        sample("RPLIDAR_C1", "lidar_local_points", frame_id="ROBOT_BASE", point_count=1,
            point_000_x_m=1., point_000_y_m=0., point_000_quality=10),
        lidar_safety_sample(config.lidar_safety, tick + 1, context.monotonic_ns, dict(age_ns=0,
            clearance_basis=config.lidar_safety.clearance_basis,
            **{f"{sector}_{key}": value for sector in ("front", "rear", "left", "right")
               for key, value in (("clearance_m", .02 if obstacle else 2.), ("observation_count", 10))})),
    )
    if config.estimation.local_provider == "robot_localization":
        # This scenario closes the external estimator boundary with explicit
        # synthetic odometry; it does not start ROS or infer pose from wheels.
        samples += (sample("LOCAL_ODOMETRY", "local_odometry", frame_id=LOCAL_FRAME_ID,
            child_frame_id="base_link", owner_generation="nav2-fixture",
            wheel_measurement_ns=context.monotonic_ns, imu_measurement_ns=context.monotonic_ns,
            estimate_monotonic_ns=context.monotonic_ns,
            x_m=0., y_m=0., yaw_rad=0., v_mps=0., omega_rad_s=0.,
            **{f"cov_{r}_{c}": .0001 if r == c else 0. for r in range(5) for c in range(5)}),)
    health = tuple(DeviceHealth(device, DeviceHealthState.OK) for device in sorted(config.critical_device_ids))
    if config.estimation.local_provider == "robot_localization":
        health += (DeviceHealth("LOCAL_ODOMETRY", DeviceHealthState.OK),)
    goal = (DataField("x_m", target_x), DataField("y_m", 0.)) if mode is CommandMode.NAVIGATE else ()
    command = CommandRequest(context, command_id, mode, goal, tick)
    return TickInputs(context, RawDeviceBatch(context, samples, health), command,
        LifecycleState.ACTIVE, navigation_input=Nav2NavigationInput(context, guidance))


def _guidance(request, *, sequence=1, generation=10, produced_ns=None, **changes):
    stamp = request.context.monotonic_ns if produced_ns is None else produced_ns
    return replace(Nav2VelocityGuidance(request.context, request.mission_id, request.goal_id,
        Nav2NavigationStatus.ACTIVE, generation, sequence, stamp, stamp + 200_000_000,
        stamp, stamp, .25, 0., request.odom_generation, request.transform_revision,
        selected_goal=request.goal or Waypoint(1., 0.), map_revision=7, child_goal_id=3,
        **(dict(target_id="person-1:tracker1", target_measurement_ns=stamp,
            target_valid_until_ns=stamp+350_000_000) if request.mode is CommandMode.FOLLOW_PERSON else {})), **changes)


def _layers(result):
    assert result.trace.fault_layer is None
    return {row.layer: row.output for row in result.trace.layers}


def _zero(result):
    assert result.final_actuation.left_output == result.final_actuation.right_output == 0.


def test_external_localization_loss_revokes_accepted_nav2_motion():
    config = _config()
    config = replace(config, estimation=replace(config.estimation, local_provider="robot_localization"))
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0))
    proposal = _guidance(control._navigation.pending_navigation_request)
    active = control.run_tick(_inputs(config, 1, proposal))
    assert any(abs(value) > 0 for value in (
        _layers(active)["L10"].left_mps, _layers(active)["L10"].right_mps))
    missing = _inputs(config, 2, proposal)
    missing = replace(missing, raw_devices=replace(missing.raw_devices,
        samples=tuple(s for s in missing.raw_devices.samples if s.kind != "local_odometry"),
        device_health=tuple(replace(h, state=DeviceHealthState.DEGRADED, reason="OWNER_EXITED")
            if h.device_id == "LOCAL_ODOMETRY" else h for h in missing.raw_devices.device_health)))
    stopped = control.run_tick(missing)
    assert _layers(stopped)["L3"].localization_quality.local_translation is QualityState.LOST
    _zero(stopped)
    control.close()


def test_native_odometry_jitter_and_origin_covariance_do_not_pulse_navigation(tmp_path):
    """The capture's 125 ms crossing is still valid native EKF evidence."""
    config = _config()
    writer = OfflineMotorSink()
    control = NativeControlComposition(writer, config)
    sink = CaptureSink("native-odom-jitter", configuration={"production_control": config})
    proposal = None
    original = None
    velocities = []
    try:
        for tick, age_ms in enumerate((110, 120, 130, 140, 130, 120, 110)):
            inputs = _inputs(config, tick, proposal, mode=CommandMode.EXPLORE)
            measured = inputs.context.monotonic_ns - age_ms*1_000_000
            samples = []
            native_covariance = None
            for sample in inputs.raw_devices.samples:
                values = {v.key: v.value for v in sample.values}
                if sample.kind == "local_odometry":
                    values.update(wheel_measurement_ns=measured, imu_measurement_ns=measured,
                        estimate_monotonic_ns=measured, cov_0_0=.5, cov_1_1=.5, cov_2_2=.5)
                    native_covariance = tuple(values[f"cov_{r}_{c}"] for r in range(5) for c in range(5))
                if sample.kind in {"local_odometry", "lidar_pose"}:
                    sample = replace(sample, captured_monotonic_ns=measured,
                        values=tuple(DataField(k, v) for k, v in values.items()))
                samples.append(sample)
            inputs = replace(inputs, raw_devices=replace(inputs.raw_devices, samples=tuple(samples)))
            result = control.run_tick(inputs)
            layers = _layers(result)
            estimate = layers["L3"]
            assert estimate.localization_quality.heading is QualityState.GOOD
            assert estimate.localization_quality.local_translation is QualityState.GOOD
            assert estimate.in_local_frame().covariance_5x5 == native_covariance
            request = control._navigation.pending_navigation_request
            assert request is not None
            if original is None:
                original = request
            assert (request.mission_id, request.goal_id, request.odom_generation) == (
                original.mission_id, original.goal_id, original.odom_generation)
            if tick:
                assert layers["L6"].reason == "NAV2_ACTIVE"
                assert result.final_actuation.enabled
                velocities.append(layers["L9"].allowed_v_mps)
            sink.write(ExecutionRecord(inputs, result))
            proposal = _guidance(request, sequence=tick+1,
                produced_ns=inputs.context.monotonic_ns+10_000_000)
        assert all(v > 0 for v in velocities)
        assert velocities == sorted(velocities)
    finally:
        control.close()
    capture = sink.finalize("PASS", tmp_path / "native-odom-jitter.json")
    assert replay_capture(capture, project_root=ROOT)["status"] == "MATCH"


def test_local_degraded_label_preserves_nav2_request_and_operational_envelope():
    from v3.layers.l9_operational_constraints import OperationalConstraintLayer

    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0, mode=CommandMode.EXPLORE))
    state = control.checkpoint().navigation
    previous_limits = control.checkpoint().operational_constraints
    proposal = _guidance(state.request, produced_ns=1_010_000_000)
    layers = _layers(control.run_tick(_inputs(config, 1, proposal, mode=CommandMode.EXPLORE)))
    try:
        for label in (QualityState.GOOD, QualityState.DEGRADED, QualityState.GOOD):
            estimate = replace(layers["L3"].in_local_frame(), localization_quality=replace(
                layers["L3"].localization_quality, local_translation=label, heading=label))
            plan, actual_state = accept_nav2_guidance(layers["L5"], estimate, None,
                Nav2NavigationInput(estimate.context, proposal), state,
                max_scan_age_ns=250_000_000, max_odom_age_ns=250_000_000)
            assert plan.reason == "NAV2_ACTIVE"
            assert actual_state.request.goal_id == state.request.goal_id
            assert actual_state.velocity_not_before_ns == proposal.produced_ns
            limiter = OperationalConstraintLayer(replace(config.operational_constraints,
                degraded_velocity_scale=.1, degraded_acceleration_scale=.1))
            limiter.restore(previous_limits)
            allowed = limiter.evaluate(layers["L8"], estimate)
            assert allowed.allowed_v_mps > 0
            if label is QualityState.GOOD:
                expected = allowed
            else:
                assert allowed == expected
    finally:
        control.close()


@pytest.mark.parametrize("v,omega", [(1.2, 1.8), (.08, 0.), (.25, .3)])
def test_nav2_l8_preserves_proposal_and_l9_owns_physical_constraints(v, omega):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0))
    proposal = _guidance(control._navigation.pending_navigation_request, v_mps=v, omega_rad_s=omega)
    result = control.run_tick(_inputs(config, 1, proposal))
    layers = _layers(result)
    assert layers["L8"].requested_v_mps == v
    assert layers["L8"].requested_omega_rad_s == omega
    wheels = layers["L10"]
    budget = config.operational_constraints.max_acceleration_mps2 * .02
    assert max(abs(wheels.left_mps), abs(wheels.right_mps)) <= budget + 1e-12
    assert abs(layers["L9"].allowed_v_mps) <= config.operational_constraints.max_v_mps
    control.close()


def test_nav2_servo_horizon_holds_before_l11_then_fresh_guidance_resumes_and_replays(tmp_path):
    config = _config()
    servo = replace(resolved_config().runtime.composition.live_control.control.servo_control,
                    require_mcu_feedback=False)
    config = replace(config, servo_control=servo)
    control = NativeControlComposition(OfflineMotorSink(), config)
    sink = CaptureSink("nav2-servo-expiry", configuration={"production_control": config})
    guidance = None
    try:
        for tick in range(3):
            inputs = _inputs(config, tick, guidance, mode=CommandMode.EXPLORE)
            result = control.run_tick(inputs)
            layers = _layers(result)
            if tick == 0:
                guidance = _guidance(control._navigation.pending_navigation_request,
                    valid_until_ns=1_020_000_000+servo.minimum_lease_ns)
            elif tick == 1:
                assert layers['L6'].reason == 'NAV2_STALE'
                assert layers['L6'].velocity_target is None
                assert control._navigation.pending_navigation_request.mission_id == layers['L5'].mission_id
                _zero(result)
                guidance = _guidance(control._navigation.pending_navigation_request, sequence=2,
                                     produced_ns=1_030_000_000)
            else:
                assert layers['L6'].status is NavigationStatus.ACTIVE
                assert result.final_actuation.safety_decision is SafetyDecision.ALLOW
                assert result.final_actuation.wheel_servo.motion_validity.valid_until_ns == guidance.valid_until_ns-1
            sink.write(ExecutionRecord(inputs, result))
    finally:
        control.close()
    capture = sink.finalize('PASS', tmp_path/'servo-horizon.json')
    replay = replay_capture(capture, project_root=ROOT)
    assert replay['status'] == 'MATCH', replay['diagnostics']


@pytest.mark.parametrize("mode", [CommandMode.NAVIGATE, CommandMode.EXPLORE])
def test_nav2_native_chain_expiry_safety_no_local_compute_and_persisted_replay(tmp_path, monkeypatch, mode):
    config = _config()
    writer = OfflineMotorSink()
    control = NativeControlComposition(writer, config)
    sink = CaptureSink("nav2-control", configuration={"production_control": config})

    def forbidden(*args, **kwargs):
        raise AssertionError("legacy mapping/planning ran in full Nav2 mode")

    monkeypatch.setattr(ShadowWorldModel, "_update_local_scan", forbidden)
    monkeypatch.setattr(ShadowWorldModel, "_update_global_coverage", forbidden)
    monkeypatch.setattr(TrajectoryRolloutComputer, "compute", forbidden)
    monkeypatch.setattr(TrajectoryNavigator, "_motion_geometry_proof", forbidden)
    active = None
    moving_ticks = 0
    restored = None
    for tick in range(13):
        inputs = _inputs(config, tick, active, obstacle=tick == 7, mode=mode)
        result = control.run_tick(control.close_inputs(inputs))
        if restored is not None:
            assert restored.run_tick(inputs) == result
        layers = _layers(result)
        if tick == 0:
            active = _guidance(control._navigation.pending_navigation_request)
        elif tick < 10:
            assert layers["L6"].status is NavigationStatus.ACTIVE
            assert layers["L7"].velocity_source is VelocitySource.NAV2
            assert layers["L8"].requested_v_mps == .25
            assert layers["L6"].motion_validity.source_context == active.source_context
            assert layers["L6"].motion_validity.valid_until_ns == active.valid_until_ns - 1
            assert layers["L6"].nav2_map_revision == 7
            moving_ticks += result.final_actuation.left_output != 0.
        else:
            # Exact source TTL boundary, including all later repeats.
            assert layers["L6"].reason == "NAV2_STALE"
            _zero(result)
        if tick == 7:
            assert result.final_actuation.safety_decision is SafetyDecision.STOP
            _zero(result)
        assert "L4" not in layers
        assert not hasattr(control._navigation, "pending_rollout_request")
        sink.write(ExecutionRecord(inputs, result))
        if tick == 5:
            restored = NativeControlComposition(OfflineMotorSink(), config)
            restored.restore(control.checkpoint())
    control.close()
    restored.close()
    assert moving_ticks > 0 and len(writer.writes) == 13
    capture = sink.finalize("PASS", tmp_path / "nav2-control.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]
    assert replay["determinism"]["repeated_trace_match"]


def test_delayed_fresh_command_after_pending_preserves_command_order_revocation_and_replay(tmp_path):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    restored = None
    sink = CaptureSink('nav2-delayed-after-pending', configuration={'production_control': config})
    request = None
    # The live failure was seq336 ACTIVE -> seq337 PENDING -> seq338 ACTIVE,
    # with the last controller result produced 51.5 ms before the PENDING.
    rows = [
        (None, None, None, None),
        (Nav2NavigationStatus.ACTIVE, 1_000_000_000, 1_030_000_000, 'NAV2_ACTIVE'),
        (Nav2NavigationStatus.PENDING, 1_040_000_000, None, 'NAV2_PENDING'),
        (Nav2NavigationStatus.ACTIVE, 1_035_000_000, None, 'NAV2_ACTIVE'),
        (Nav2NavigationStatus.PENDING, 1_080_000_000, None, 'NAV2_PENDING'),
        (Nav2NavigationStatus.ACTIVE, 1_030_000_000, None, 'NAV2_SUPERSEDED'),
        (Nav2NavigationStatus.ACTIVE, 1_090_000_000, None, 'NAV2_ACTIVE'),
        (Nav2NavigationStatus.STALE, 1_140_000_000, None, 'NAV2_STALE'),
        (Nav2NavigationStatus.PENDING, 1_160_000_000, None, 'NAV2_PENDING'),
        (Nav2NavigationStatus.ACTIVE, 1_130_000_000, None, 'NAV2_SUPERSEDED'),
        (Nav2NavigationStatus.ACTIVE, 1_170_000_000, None, 'NAV2_ACTIVE'),
        (Nav2NavigationStatus.ACTIVE, 1_180_000_000, 1_220_000_000, 'NAV2_STALE'),
    ]
    try:
        for tick, (status, stamp, deadline, reason) in enumerate(rows):
            guidance = None if status is None else _guidance(request,
                sequence=336+tick, produced_ns=stamp, status=status,
                v_mps=.25 if status is Nav2NavigationStatus.ACTIVE else 0.)
            if deadline is not None:
                guidance = replace(guidance, valid_until_ns=deadline)
            inputs = control.close_inputs(_inputs(config, tick, guidance, mode=CommandMode.EXPLORE))
            result = control.run_tick(inputs)
            if restored is not None:
                assert restored.run_tick(inputs) == result
            layers = _layers(result)
            if tick == 0:
                request = control._navigation.pending_navigation_request
            else:
                assert layers['L6'].reason == reason
                if reason == 'NAV2_ACTIVE':
                    validity = layers['L6'].motion_validity
                    assert validity.source_context == guidance.source_context
                    assert validity.valid_until_ns == guidance.valid_until_ns-1
                else:
                    _zero(result)
            if tick == 2:
                restored = NativeControlComposition(OfflineMotorSink(), config)
                restored.restore(control.checkpoint())
            sink.write(ExecutionRecord(inputs, result))
    finally:
        control.close()
        if restored is not None:
            restored.close()
    capture = sink.finalize('PASS', tmp_path/'nav2-delayed-after-pending.json')
    replay = replay_capture(capture, project_root=ROOT)
    assert replay['status'] == 'MATCH', replay['diagnostics']


def test_nav2_mission_restart_superseded_sequence_and_sensor_staleness_fail_closed():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0))
    first = _guidance(control._navigation.pending_navigation_request)
    result = control.run_tick(_inputs(config, 1, first, command_id="new"))
    assert _layers(result)["L6"].reason == "NAV2_IDENTITY_MISMATCH"
    _zero(result)
    request = control._navigation.pending_navigation_request
    restarted = _guidance(request, generation=20, produced_ns=request.context.monotonic_ns)
    result = control.run_tick(_inputs(config, 2, restarted, command_id="new"))
    assert _layers(result)["L6"].status is NavigationStatus.ACTIVE
    for tick, invalid in ((3, replace(restarted, worker_generation=19, command_sequence=20)),
            (4, replace(restarted, command_sequence=0)),
            (5, replace(restarted, v_mps=.3))):
        result = control.run_tick(_inputs(config, tick, invalid, command_id="new"))
        assert _layers(result)["L6"].reason == "NAV2_SUPERSEDED"
        _zero(result)
    stale = _guidance(control._navigation.pending_navigation_request, generation=20,
        sequence=2, scan_measurement_ns=1)
    result = control.run_tick(_inputs(config, 6, stale, command_id="new"))
    assert _layers(result)["L6"].reason == "NAV2_SENSOR_STALE"
    _zero(result)
    control.close()


@pytest.mark.parametrize("mode", [CommandMode.NAVIGATE, CommandMode.EXPLORE])
def test_localization_hold_keeps_live_planning_request_zero_motor_and_replay(tmp_path, mode):
    """A brief L3 loss must not restart Room Cruise's frontier discovery."""
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    sink = CaptureSink("nav2-quality-hold", configuration={"production_control": config})
    restored = None
    first_request = None
    proposal = None
    try:
        for tick in range(30):
            inputs = _inputs(config, tick, proposal, mode=mode)
            samples = inputs.raw_devices.samples
            if 3 <= tick < 24:
                # The native odometry owner is unavailable; a cached pose or
                # a fresh SLAM correction cannot replace its original lineage.
                samples = tuple(s for s in samples if s.kind != "local_odometry")
                inputs = replace(inputs, raw_devices=replace(inputs.raw_devices,
                    device_health=tuple(replace(h, state=DeviceHealthState.DEGRADED,
                        reason="OWNER_UNAVAILABLE") if h.device_id == "LOCAL_ODOMETRY" else h
                        for h in inputs.raw_devices.device_health)))
            inputs = control.close_inputs(replace(inputs,
                raw_devices=replace(inputs.raw_devices, samples=samples)))
            result = control.run_tick(inputs)
            if restored is not None:
                assert restored.run_tick(inputs) == result
            layers = _layers(result)
            request = control._navigation.pending_navigation_request
            assert request is not None
            if first_request is None:
                first_request = request
            assert (request.mission_id, request.goal_id, request.goal, request.odom_generation) == (
                first_request.mission_id, first_request.goal_id, first_request.goal,
                first_request.odom_generation)
            assert request.context == inputs.context
            if 3 <= tick < 24:
                assert layers["L3"].localization_quality.local_translation is QualityState.LOST
                assert layers["L6"].reason == "NAV2_LOCALIZATION_HOLD"
                _zero(result)
            elif tick:
                assert layers["L6"].reason == "NAV2_ACTIVE"
                assert layers["L6"].nav2_child_goal_id == proposal.child_goal_id
                assert layers["L6"].motion_validity.source_context == proposal.source_context
                assert layers["L6"].motion_validity.valid_until_ns == proposal.valid_until_ns-1
            if tick == 12:
                restored = NativeControlComposition(OfflineMotorSink(), config)
                restored.restore(control.checkpoint())
            sink.write(ExecutionRecord(inputs, result))
            proposal = _guidance(request, sequence=tick+1,
                produced_ns=inputs.context.monotonic_ns+10_000_000)
        # Explicit STOP still cancels planning even if localization is held.
        stopped = _inputs(config, 30, proposal, mode=CommandMode.STOP)
        result = control.run_tick(stopped)
        assert control._navigation.pending_navigation_request is None
        _zero(result)
        sink.write(ExecutionRecord(stopped, result))
    finally:
        control.close()
        if restored is not None:
            restored.close()
    capture = sink.finalize("PASS", tmp_path / "nav2-quality-hold.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


@pytest.mark.parametrize("invalid", ["startup", "generation", "discontinuity", "frame", "mission"])
def test_quality_hold_never_starts_or_rebinds_invalid_planning_request(invalid):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    result = control.run_tick(_inputs(config, 0, mode=CommandMode.EXPLORE))
    layers = _layers(result)
    state = control.checkpoint().navigation
    mission = replace(layers["L5"], context=TickContext(1, 1_020_000_000))
    estimate = replace(layers["L3"].in_local_frame(), context=mission.context,
        localization_quality=healthy_localization(local_translation=QualityState.LOST))
    world = None
    if invalid == "startup":
        state = Nav2GuidanceState()
    elif invalid == "generation":
        estimate = replace(estimate, localization_quality=replace(
            estimate.localization_quality, generation=1))
    elif invalid == "discontinuity":
        estimate = replace(estimate, localization_quality=replace(
            estimate.localization_quality, local_pose_continuous=False))
    elif invalid == "frame":
        estimate = replace(estimate, local_pose=None, global_pose=None, map_to_odom=None)
    else:
        mission = replace(mission, mission_id="replacement")
    plan, state = accept_nav2_guidance(mission, estimate, world, None, state,
        max_scan_age_ns=250_000_000, max_odom_age_ns=250_000_000)
    assert plan.reason == "NAV2_LOCALIZATION_HOLD" and plan.velocity_target is None
    assert state.request is None
    control.close()


@pytest.mark.parametrize("quality_loss", [dict(local_translation=QualityState.LOST),
    dict(heading=QualityState.LOST), dict(global_position=QualityState.LOST)])
def test_quality_recovery_requires_new_velocity_without_renewing_source_evidence(quality_loss):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    layers = _layers(control.run_tick(_inputs(config, 0, mode=CommandMode.EXPLORE)))
    state = control.checkpoint().navigation
    original = state.request

    def evaluate(tick, quality, guidance, previous):
        context = TickContext(tick, 1_000_000_000+tick*20_000_000)
        return accept_nav2_guidance(replace(layers["L5"], context=context),
            replace(layers["L3"].in_local_frame(), context=context, localization_quality=quality),
            None, Nav2NavigationInput(context, guidance), previous,
            max_scan_age_ns=250_000_000, max_odom_age_ns=250_000_000)

    old = _guidance(original, produced_ns=1_010_000_000)
    plan, held = evaluate(1, healthy_localization(**quality_loss), old, state)
    assert plan.reason == "NAV2_LOCALIZATION_HOLD" and plan.velocity_target is None
    assert held.request.context == TickContext(1, 1_020_000_000)
    assert held.velocity_not_before_ns == 1_020_000_000
    stop = MissionManager(config.mission).evaluate(_inputs(config, 1, mode=CommandMode.STOP).command)
    for stopped in (stop, replace(layers["L5"], context=held.request.context,
            lifecycle=MissionLifecycle.CANCELLED)):
        _, cancelled = accept_nav2_guidance(stopped,
            replace(layers["L3"].in_local_frame(), context=stopped.context,
                localization_quality=healthy_localization(**quality_loss)),
            None, None, held,
            max_scan_age_ns=250_000_000, max_odom_age_ns=250_000_000)
        assert cancelled.request is None
    plan, resumed = evaluate(2, healthy_localization(), old, held)
    assert plan.reason == "NAV2_SUPERSEDED" and plan.velocity_target is None
    fresh = _guidance(held.request, sequence=2, produced_ns=1_030_000_000)
    plan, resumed = evaluate(3, healthy_localization(), fresh, resumed)
    assert plan.reason == "NAV2_ACTIVE"
    assert plan.motion_validity.source_context == fresh.source_context
    assert plan.motion_validity.valid_until_ns == fresh.valid_until_ns-1
    expired = replace(fresh, command_sequence=3, valid_until_ns=1_070_000_000)
    plan, _ = evaluate(4, healthy_localization(), expired, resumed)
    assert plan.reason == "NAV2_STALE" and plan.velocity_target is None
    control.close()


@pytest.mark.parametrize("target_x,expected", [(0., NavigationStatus.COMPLETE), (1., NavigationStatus.IDLE)])
def test_nav2_success_requires_independently_measured_target(target_x, expected):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0, target_x=target_x))
    succeeded = _guidance(control._navigation.pending_navigation_request,
        status=Nav2NavigationStatus.SUCCEEDED, v_mps=0., omega_rad_s=0.)
    result = control.run_tick(_inputs(config, 1, succeeded, target_x=target_x))
    assert _layers(result)["L6"].status is expected
    _zero(result)
    control.close()


def test_nav2_explore_preserves_l5_identity_and_selected_map_goal_lineage():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0, mode=CommandMode.EXPLORE))
    request = control._navigation.pending_navigation_request
    assert request.goal is None
    guidance = _guidance(request)
    result = control.run_tick(_inputs(config, 1, guidance, mode=CommandMode.EXPLORE))
    layers = _layers(result)
    assert layers["L5"].mission_id == layers["L6"].mission_id == request.mission_id
    assert layers["L6"].nav2_goal == guidance.selected_goal
    assert layers["L6"].nav2_child_goal_id == 3
    assert control.checkpoint().navigation.last_guidance == guidance
    control.close()


@pytest.mark.parametrize("v,omega,sector", [(-.19, 0., "rear"), (0., 1.1, "left")])
@pytest.mark.parametrize("evidence", ["clear", "blocked", "unobserved"])
def test_nav2_recovery_proposals_keep_final_directional_lidar_safety(v, omega, sector, evidence):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    control.run_tick(_inputs(config, 0, mode=CommandMode.EXPLORE))
    moving = False
    for tick in range(1, 15):
        proposal = _guidance(control._navigation.pending_navigation_request,
            sequence=tick, v_mps=v, omega_rad_s=omega)
        inputs = _inputs(config, tick, proposal, mode=CommandMode.EXPLORE)
        if evidence != "clear":
            samples = tuple(lidar_safety_sample(config.lidar_safety, sample.sequence,
                sample.captured_monotonic_ns, {
                    field.key: (.01 if evidence == "blocked" else 0)
                    if field.key == sector+("_clearance_m" if evidence == "blocked" else "_observation_count")
                    else field.value for field in sample.values})
                if sample.kind == "lidar_safety_clearance" else sample
                for sample in inputs.raw_devices.samples)
            inputs = replace(inputs, raw_devices=replace(inputs.raw_devices, samples=samples))
        result = control.run_tick(inputs)
        assert _layers(result)["L6"].status is NavigationStatus.ACTIVE
        if evidence != "clear":
            _zero(result)
        else:
            moving |= bool(result.final_actuation.left_output or result.final_actuation.right_output)
    assert moving is (evidence == "clear")
    control.close()


def test_local_target_binds_once_and_old_transform_source_is_validated_against_request():
    config = _config()
    manager = MissionManager(config.mission)
    navigator = TrajectoryNavigator(config.navigation, async_config=config.async_l6)
    c0 = TickContext(0, 1_000_000_000)
    command = CommandRequest(c0, "local", CommandMode.NAVIGATE,
        (DataField("x_m", 1.), DataField("y_m", 0.), DataField("frame_id", LOCAL_FRAME_ID)), 0)

    def scene(context, offset, revision):
        estimate = RobotEstimate(context, LOCAL_FRAME_ID, 0., 0., 0., 0., 0., (0.,)*25,
            localization_quality=healthy_localization(), local_pose=Pose2D(LOCAL_FRAME_ID, 0., 0., 0.),
            global_pose=Pose2D(GLOBAL_FRAME_ID, offset, 0., 0.),
            map_to_odom=Pose2D(GLOBAL_FRAME_ID, offset, 0., 0.), transform_revision=revision)
        return estimate, WorldSnapshot(context, LOCAL_FRAME_ID, 0, (), 0)

    estimate, world = scene(c0, 2., 5)
    navigator.evaluate_with_nav2(manager.evaluate(command), estimate, world, Nav2NavigationInput(c0))
    request = navigator.pending_navigation_request
    assert request.goal == Waypoint(3., 0.)
    c1 = TickContext(1, 1_020_000_000)
    estimate, world = scene(c1, 2.1, 6)
    plan = navigator.evaluate_with_nav2(manager.evaluate(replace(command, context=c1, expiry_tick=1)),
        estimate, world, Nav2NavigationInput(c1, _guidance(request)))
    assert plan.status is NavigationStatus.ACTIVE
    assert navigator.pending_navigation_request.goal == request.goal
    # A local target belongs to its original odometry epoch; repeated HOLD
    # ticks cannot silently reinterpret it after that epoch has changed.
    for tick in (2, 3):
        context = TickContext(tick, 1_000_000_000 + tick * 20_000_000)
        estimate, world = scene(context, 3., 7)
        estimate = replace(estimate, localization_quality=healthy_localization(generation=1))
        plan = navigator.evaluate_with_nav2(manager.evaluate(replace(command,
            context=context, expiry_tick=tick)), estimate, world, Nav2NavigationInput(context))
        assert plan.reason == "NAV2_LOCAL_GOAL_ODOM_RESET"
        assert navigator.pending_navigation_request is None


def test_custom_mission_goal_tolerances_reach_the_issued_nav2_request():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    inputs = _inputs(config, 0)
    inputs = replace(inputs, command=replace(inputs.command, goal=inputs.command.goal + (
        DataField("goal_tolerance_m", .015), DataField("yaw_tolerance_rad", .025))))
    result = control.run_tick(inputs)
    mission = _layers(result)["L5"]
    request = control._navigation.pending_navigation_request
    assert request.goal_tolerance_m == mission.constraints.goal_tolerance_m == .015
    assert request.yaw_tolerance_rad == mission.constraints.yaw_tolerance_rad == .025
    assert control.checkpoint().navigation.issued_requests[-1] == request
    control.close()


def test_expired_cached_guidance_stays_stale_after_request_history_prunes_and_preserves_highwater():
    """Native 2026-11-09 capture's first bad boundary: tick 8604, seq 51.

    The original request aged 400609331 ns; its command had already expired
    146798901 ns earlier. Pruning its request is not identity corruption.
    """
    config = _config()
    context = TickContext(8604, 3266153283428)
    command_id = "operator-roomcruise-1794253513478255858-13158"
    manager = MissionManager(config.mission)
    mission = manager.evaluate(CommandRequest(context, command_id, CommandMode.EXPLORE,
        (DataField("max_v_mps", .3), DataField("max_omega_rad_s", 1.4)), context.tick_id))
    source = TickContext(8584, 3265752674097)
    source_request = Nav2NavigationRequest(source, mission.mission_id, mission.mission_id,
        CommandMode.EXPLORE, None, .3, 1.4, 0, 0)
    guidance = Nav2VelocityGuidance(source, mission.mission_id, mission.mission_id,
        Nav2NavigationStatus.STALE, 3124876239156, 51, 3265806484527, 3266006484527,
        3265431267364, 3265774403347, 0., 0., 0, 0,
        selected_goal=Waypoint(.5426393857075631, .05820569426254796, -.8960553845713439),
        map_revision=64, child_goal_id=1)
    estimate = RobotEstimate(context, LOCAL_FRAME_ID, 0., 0., 0., 0., 0., (0.,) * 25,
        localization_quality=healthy_localization(),
        local_pose=Pose2D(LOCAL_FRAME_ID, 0., 0., 0.),
        global_pose=Pose2D(GLOBAL_FRAME_ID, 0., 0., 0.),
        map_to_odom=Pose2D(GLOBAL_FRAME_ID, 0., 0., 0.))
    world = WorldSnapshot(context, LOCAL_FRAME_ID, 0, (), 0)
    state = Nav2GuidanceState(mission_id=mission.mission_id,
        mission_started=TickContext(8386, 3261792703915),
        request=source_request, last_guidance=guidance, issued_requests=(source_request,))

    def evaluate(value, previous=state):
        return accept_nav2_guidance(mission, estimate, world,
            Nav2NavigationInput(context, value), previous,
            max_scan_age_ns=config.navigation.max_world_freshness_ns,
            max_odom_age_ns=config.navigation.max_world_freshness_ns)

    plan, result = evaluate(guidance)
    assert plan.reason == "NAV2_STALE" and plan.velocity_target is None
    assert all(item.context != source for item in result.issued_requests)
    assert result.last_guidance is guidance
    # An expired newer sequence must not replace accepted highwater; an older
    # generation still remains explicitly superseded, regardless of expiry.
    _, result = evaluate(replace(guidance, command_sequence=52))
    assert result.last_guidance is guidance
    plan, result = evaluate(replace(guidance, worker_generation=guidance.worker_generation - 1))
    assert plan.reason == "NAV2_SUPERSEDED" and result.last_guidance is guidance
    plan, _ = evaluate(replace(guidance, mission_id="another-mission"))
    assert plan.reason == "NAV2_IDENTITY_MISMATCH"
    # Moving the expiry check does not admit a fresh result whose originating
    # request no longer belongs to the closed issued-request history.
    plan, result = evaluate(replace(guidance, command_sequence=52,
        produced_ns=context.monotonic_ns - 1, valid_until_ns=context.monotonic_ns + 100_000_000))
    assert plan.reason == "NAV2_IDENTITY_MISMATCH" and result.last_guidance is guidance
