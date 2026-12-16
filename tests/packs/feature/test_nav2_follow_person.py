"""Moving-person liveness, continuous native session and canonical revocation."""
from dataclasses import replace

import pytest

from rig import ROOT
from test_nav2_control_integration import _config, _guidance, _inputs, _layers, _zero
from test_nav2_navigation import request
from v3.adapters.nav2_navigation import request_packet
from v3.capture import CaptureSink
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import NativeControlComposition
from v3.contracts import (CommandMode, DataField, DeviceHealth, DeviceHealthState,
    DeviceSample, NavigationStatus, QualityState, VelocitySource, Waypoint)
from v3.execution import ExecutionRecord
from v3.layers._l6_nav2 import Nav2GuidanceState, accept_nav2_guidance
from v3.layers.l6_navigation import TrajectoryRolloutComputer
from v3.contracts.navigation import Nav2NavigationInput
from v3.nav2_navigation_bridge import (NativeVelocityOrder, same_navigation_session,
    validate_request, velocity_lifetime, velocity_request)
from v3.replay import replay_capture
from v3 import control_cli


def follow_request(now=1_000_000_000, **changes):
    return request(now, mode=CommandMode.FOLLOW_PERSON, target_id="person-1",
        target_measurement_ns=now-20_000_000, target_valid_until_ns=now+330_000_000,
        **changes)


def test_dynamic_goal_is_same_action_but_target_and_fixed_goal_changes_are_not():
    first = request_packet(follow_request())
    moved = {**first, "goal": [2., .2, None], "source_ns": first["source_ns"]+50_000_000}
    validate_request(moved, moved["source_ns"])
    assert same_navigation_session(first, moved)
    assert not same_navigation_session(first, {**moved, "target_id": "person-2"})
    assert not same_navigation_session(first, {**moved, "goal_id": "resumed"})
    fixed = request_packet(request())
    assert not same_navigation_session(fixed, {**fixed, "goal": moved["goal"]})
    # Production-time request binding cannot relabel a queued old command.
    assert velocity_request([(first, "old"), (moved, "new")], (moved, "new"),
        moved["source_ns"]-1)[0] is first


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("same_stamp", [False, True])
def test_native_output_ports_share_order_and_hard_revoke_cannot_resume(reverse, same_stamp):
    order = NativeVelocityOrder()
    motion = (10, False, False)
    standoff = (10 if same_stamp else 20, True, True)
    for stamp, zero, normal in ([standoff, motion] if reverse else [motion, standoff]):
        order.accept(stamp, zero=zero, standoff=normal, action=1, following=True)
    assert order.last == (standoff[0], 1)
    hard_stamp = standoff[0] if same_stamp else 30
    assert order.accept(hard_stamp, zero=True, standoff=False, action=1, following=True)
    assert not order.accept(40, zero=True, standoff=True, action=1, following=True)
    assert not order.accept(50, zero=False, standoff=False, action=1, following=True)
    assert not order.accept(5, zero=False, standoff=False, action=2, following=True)
    assert order.accept(60, zero=False, standoff=False, action=2, following=True)


def test_target_republication_never_extends_original_expiry():
    packet = request_packet(follow_request())
    packet["source_ns"] = packet["target_valid_until_ns"]-30_000_000
    now = packet["source_ns"]+10_000_000
    validate_request(packet, now)
    deadline = velocity_lifetime(packet, now_ns=now, produced_ns=now,
        accepted_ns=packet["source_ns"], scan_ns=now, odom_ns=now, tf_ns=now)
    assert deadline == packet["target_valid_until_ns"]
    with pytest.raises(ValueError, match="expired"):
        validate_request(packet, deadline)
    assert velocity_lifetime(packet, now_ns=deadline, produced_ns=deadline,
        accepted_ns=packet["source_ns"], scan_ns=deadline, odom_ns=deadline, tf_ns=deadline) is None


def test_command_admission_waits_for_current_readiness_without_publishing(tmp_path, monkeypatch):
    clock = [1.]
    reads = []
    def status(path):
        reads.append(clock[0])
        return dict(state="RUNNING", ready_for_active=clock[0] >= 1.1,
            monotonic_ns=int(clock[0]*1e9))
    monkeypatch.setattr(control_cli, "_read_status", status)
    monkeypatch.setattr(control_cli.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(control_cli.time, "monotonic_ns", lambda: int(clock[0]*1e9))
    monkeypatch.setattr(control_cli.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0]+seconds))
    control_cli._active_preflight(tmp_path / "status")
    assert len(reads) > 1 and 1.1 <= clock[0] < 1.2
    monkeypatch.setattr(control_cli, "_read_status", lambda path: dict(state="RUNNING",
        ready_for_active=False, monotonic_ns=int(clock[0]*1e9)))
    started = clock[0]
    with pytest.raises(ValueError, match="ready=False"):
        control_cli._active_preflight(tmp_path / "status", timeout_s=.2)
    assert clock[0] == pytest.approx(started+.2)


def person_inputs(config, tick, guidance=None, *, x=1.8, y=0., observed=True,
                  mode=CommandMode.FOLLOW_PERSON, health=DeviceHealthState.OK,
                  measurement_age_ns=0, vx_mps=0.):
    inputs = _inputs(config, tick, guidance, mode=mode)
    samples = inputs.raw_devices.samples
    if observed:
        samples += (DeviceSample("PERSON_DETECTOR_FRONT", "obstacle_track", tick,
            inputs.context.monotonic_ns-measurement_age_ns, tuple(DataField(k, v) for k, v in dict(
                track_id="person-1", x_m=x, y_m=y, radius_m=.18, vx_mps=vx_mps, vy_mps=0.,
                confidence=1.).items())),)
    return replace(inputs, raw_devices=replace(inputs.raw_devices, samples=samples,
        device_health=inputs.raw_devices.device_health + (
            DeviceHealth("PERSON_DETECTOR_FRONT", health,
                None if health is DeviceHealthState.OK else "TEST_UNAVAILABLE"),)))


@pytest.mark.parametrize("handoff", ["close", "loss", "capability", "stop"])
def test_follow_native_chain_handoff_rejects_late_action_and_replays(tmp_path, monkeypatch, handoff):
    def forbidden(*args, **kwargs):
        pytest.fail("full Nav2 following ran a second V3 rollout")
    monkeypatch.setattr(TrajectoryRolloutComputer, "compute", forbidden)
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    sink = CaptureSink("follow", configuration={"production_control": config})
    try:
        def step(tick, guidance=None, **options):
            inputs = person_inputs(config, tick, guidance, **options)
            result = control.run_tick(inputs)
            sink.write(ExecutionRecord(inputs, result))
            return _layers(result), result
        initial, _ = step(0)
        assert initial["L4"].local_costmap is None
        first = control._navigation.pending_navigation_request
        assert first.mode is CommandMode.FOLLOW_PERSON
        assert first.goal.x_m == 1.8  # Native Following Server receives the person, not a stand-off goal.
        proposal = _guidance(first, v_mps=.15)
        active, _ = step(1, proposal)
        assert active["L6"].velocity_source is VelocitySource.NAV2
        assert active["L6"].status is NavigationStatus.ACTIVE
        moved, _ = step(2, proposal, x=2.)
        updated = control._navigation.pending_navigation_request
        assert updated.goal_id == first.goal_id and updated.goal != first.goal
        assert moved["L6"].motion_validity.source_context == first.context
        next_tick = 21 if handoff == "loss" else 3
        for tick in range(3, next_tick):
            step(tick, observed=False)
        options = dict(close=dict(x=.6),
            loss=dict(observed=False), capability=dict(health=DeviceHealthState.DEGRADED),
            stop=dict(mode=CommandMode.STOP))[handoff]
        held, result = step(next_tick, proposal, **options)
        assert control._navigation.pending_navigation_request is None
        _zero(result)
        # A local handoff ends the old forward action immediately. A later
        # forward request cannot reuse its still-queued native proposal.
        if handoff != "stop":
            resumed, result = step(next_tick+1, proposal, x=2.)
            renewed = control._navigation.pending_navigation_request
            if renewed is not None:
                assert renewed.goal_id != first.goal_id
                assert resumed["L6"].reason == "NAV2_IDENTITY_MISMATCH"
                _zero(result)
    finally:
        control.close()
    capture = sink.finalize("PASS", tmp_path / "follow.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


@pytest.mark.parametrize("x,y", [(1.1, 0.), (1.6, 1.5)])
def test_native_following_owns_standoff_and_steering_without_action_handoff(x, y):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    try:
        control.run_tick(person_inputs(config, 0))
        first = control._navigation.pending_navigation_request
        active = control.run_tick(person_inputs(config, 1, _guidance(first), x=x, y=y))
        request = control._navigation.pending_navigation_request
        assert request.goal_id == first.goal_id
        assert _layers(active)["L6"].velocity_source is VelocitySource.NAV2
        assert request_packet(request)["frame_id"] == "R2B4_ODOM_LOCAL"
    finally:
        control.close()


def test_target_prediction_is_not_published_as_a_new_measurement():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    try:
        control.run_tick(person_inputs(config, 0, vx_mps=.3))
        original = control._navigation.pending_navigation_request
        control.run_tick(person_inputs(config, 5, observed=False))
        repeated = control._navigation.pending_navigation_request
        assert repeated.goal.x_m == pytest.approx(original.goal.x_m)
        assert repeated.target_measurement_ns == original.target_measurement_ns
        assert repeated.target_valid_until_ns == original.target_valid_until_ns
    finally:
        control.close()


@pytest.mark.parametrize("revocation", ["stop", "capability", "expired"])
def test_native_standoff_brakes_within_ramp_but_revocation_is_immediate_and_replays(tmp_path, revocation):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    sink = CaptureSink("following-brake", configuration={"production_control": config})
    try:
        def step(tick, guidance=None, **options):
            inputs = person_inputs(config, tick, guidance, **options)
            result = control.run_tick(inputs)
            sink.write(ExecutionRecord(inputs, result))
            return _layers(result), result
        step(0)
        for tick in range(1, 9):
            request = control._navigation.pending_navigation_request
            previous, _ = step(tick, _guidance(request, sequence=tick, v_mps=.25))
        request = control._navigation.pending_navigation_request
        zero = _guidance(request, sequence=9, v_mps=0., omega_rad_s=0., controlled_stop=True)
        braking, _ = step(9, zero)
        assert braking["L8"].stop_reason is None
        assert not braking["L9"].motion_revoked
        assert 0 < braking["L9"].allowed_v_mps < previous["L9"].allowed_v_mps
        tick = 30 if revocation == "expired" else 10
        for intermediate in range(10, tick):
            step(intermediate, zero)
        options = {"mode": CommandMode.STOP} if revocation == "stop" else (
            {"health": DeviceHealthState.DEGRADED} if revocation == "capability" else {})
        held, result = step(tick, zero, **options)
        assert held["L9"].motion_revoked
        _zero(result)
    finally:
        control.close()
    capture = sink.finalize("PASS", tmp_path / "braking.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


def test_standoff_marker_cannot_smooth_other_nav2_stops_or_positive_guidance():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    try:
        control.run_tick(person_inputs(config, 0, mode=CommandMode.NAVIGATE))
        request = control._navigation.pending_navigation_request
        with pytest.raises(ValueError, match="active zero"):
            _guidance(request, controlled_stop=True)
        zero = _guidance(request, v_mps=0., omega_rad_s=0., controlled_stop=True)
        result = control.run_tick(person_inputs(config, 1, zero, mode=CommandMode.NAVIGATE))
        layers = _layers(result)
        assert not layers["L6"].controlled_stop
        assert layers["L9"].motion_revoked
        _zero(result)
    finally:
        control.close()


def test_fresh_person_cannot_reauthorize_a_cached_command_from_expired_target():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    try:
        layers = _layers(control.run_tick(person_inputs(config, 0)))
        mission, estimate, world = (layers[key] for key in ("L5", "L3", "L4"))
        stamp = mission.context.monotonic_ns
        target = replace(world.obstacle_tracks[0], measurement_monotonic_ns=stamp-300_000_000,
            prediction_valid_until_ns=stamp+50_000_000)
        state = Nav2GuidanceState()
        def step(tick, target, guidance=None):
            nonlocal state
            context = replace(mission.context, tick_id=tick, monotonic_ns=stamp+tick*20_000_000)
            plan, state = accept_nav2_guidance(replace(mission, context=context),
                replace(estimate.in_local_frame(), context=context), replace(world, context=context),
                Nav2NavigationInput(context, guidance), state,
                max_scan_age_ns=600_000_000, max_odom_age_ns=600_000_000,
                follow_goal=Waypoint(.8, 0.), follow_target=target)
            return plan
        step(0, target)
        first = state.request
        proposal = _guidance(first, v_mps=.15)
        target = replace(target, measurement_monotonic_ns=stamp+20_000_000,
            prediction_valid_until_ns=stamp+370_000_000)
        plan = step(1, target, proposal)
        assert plan.motion_validity.valid_until_ns < proposal.valid_until_ns
        assert plan.motion_validity.valid_until_ns == first.target_valid_until_ns-1
        plan = step(3, target, proposal)
        assert plan.reason == "NAV2_PERSON_STALE" and plan.velocity_target is None
        fresh = _guidance(state.request, sequence=2, v_mps=.15)
        assert step(4, target, fresh).status is NavigationStatus.ACTIVE
    finally:
        control.close()


def test_following_requires_local_pose_but_has_no_global_map_dependency():
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    try:
        layers = _layers(control.run_tick(person_inputs(config, 0)))
        mission, estimate, world = (layers[key] for key in ("L5", "L3", "L4"))
        target = world.obstacle_tracks[0]
        estimate = replace(estimate.in_local_frame(), map_to_odom=None, local_pose=None, global_pose=None,
            localization_quality=replace(estimate.localization_quality, global_position=QualityState.LOST))
        _, state = accept_nav2_guidance(mission, estimate, world, None,
            Nav2GuidanceState(), max_scan_age_ns=600_000_000, max_odom_age_ns=600_000_000,
            follow_goal=Waypoint(target.x_m, target.y_m), follow_target=target)
        context = replace(mission.context, tick_id=1, monotonic_ns=mission.context.monotonic_ns+20_000_000)
        mission, estimate, world = (replace(value, context=context) for value in (mission, estimate, world))
        plan, _ = accept_nav2_guidance(mission, estimate, world,
            Nav2NavigationInput(mission.context, _guidance(state.request)), state,
            max_scan_age_ns=600_000_000, max_odom_age_ns=600_000_000,
            follow_goal=Waypoint(target.x_m, target.y_m), follow_target=target)
        assert plan.status is NavigationStatus.ACTIVE
        assert not plan.motion_validity.localization_requirement.global_position
        lost = replace(estimate, localization_quality=replace(estimate.localization_quality,
            local_translation=QualityState.LOST))
        plan, _ = accept_nav2_guidance(mission, lost, world,
            Nav2NavigationInput(mission.context, _guidance(state.request)), state,
            max_scan_age_ns=600_000_000, max_odom_age_ns=600_000_000,
            follow_goal=Waypoint(target.x_m, target.y_m), follow_target=target)
        assert plan.velocity_target is None
    finally:
        control.close()
