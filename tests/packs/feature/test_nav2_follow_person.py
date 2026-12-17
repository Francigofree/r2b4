"""Following owner identity, native provenance and canonical revocation."""
from dataclasses import replace

import pytest
from rig import ROOT
from test_nav2_control_integration import _config, _guidance, _inputs, _layers, _zero
from test_nav2_navigation import request
from v3.adapters.nav2_navigation import request_packet
from v3.capture import CaptureSink
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import NativeControlComposition
from v3.contracts import CommandMode, NavigationStatus, VelocitySource
from v3.contracts.navigation import Nav2NavigationStatus
from v3.execution import ExecutionRecord
from v3.layers.l6_navigation import TrajectoryRolloutComputer
from v3.nav2_navigation_bridge import (
    NativeVelocityOrder, NavigationSensorHold, following_failure_status,
    same_navigation_session, validate_request, velocity_lifetime,
)
from v3.replay import replay_capture
from v3 import control_cli


def follow_request(now=1_000_000_000, **changes):
    return request(now, mode=CommandMode.FOLLOW_PERSON, goal=None, **changes)


def test_follow_request_is_an_intent_and_rejects_core_supplied_person_measurements():
    first = {**request_packet(follow_request()), "odom_source_session_id": 42, "odom_source_pid": 123}
    validate_request(first, first["source_ns"])
    assert first["goal"] is None and first["target_measurement_ns"] is None
    renewed = {**first, "source_ns": first["source_ns"]+50_000_000}
    assert same_navigation_session(first, renewed)
    assert not same_navigation_session(first, {**renewed, "odom_generation": 3})
    with pytest.raises(ValueError, match="Following owner"):
        validate_request({**first,"target_measurement_ns":first["source_ns"],
            "target_valid_until_ns":first["source_ns"]+300_000_000}, first["source_ns"])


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



def test_native_target_original_expiry_caps_command_lifetime():
    packet = {**request_packet(follow_request()), "target_measurement_ns":980_000_000,
        "target_valid_until_ns":1_050_000_000}
    deadline = velocity_lifetime(packet, now_ns=1_020_000_000, produced_ns=1_010_000_000,
        accepted_ns=1_000_000_000, scan_ns=1_000_000_000, odom_ns=1_000_000_000, tf_ns=1_000_000_000)
    assert deadline == packet["target_valid_until_ns"]
    assert velocity_lifetime(packet, now_ns=deadline, produced_ns=deadline,
        accepted_ns=1_000_000_000, scan_ns=deadline, odom_ns=deadline, tf_ns=deadline) is None


@pytest.mark.parametrize("result_status,error_code", [(5, 901), (4, 901), (6, 902), (6, 0)])
def test_following_non_tf_abort_or_cancel_remains_terminal(result_status, error_code):
    hold = NavigationSensorHold()
    assert following_failure_status(hold, 1_000_000_000, result_status=result_status,
        error_code=error_code, tf_error_code=901) == "FAILED"
    assert hold.episodes == 0 and not hold.active


def test_completed_following_tf_abort_requires_new_evidence_and_has_a_finite_budget():
    hold = NavigationSensorHold()
    for episode in range(1, 5):
        now = episode * 1_000_000_000
        status = following_failure_status(hold, now, result_status=6,
            error_code=901, tf_error_code=901)
        assert status == ("FAILED" if episode == 4 else "STALE")
        assert hold.episodes == episode and hold.active
        hold.revalidate(now+10, now+10, [now+10, now+10, now],
            fresh=True, action_pending=False)
        assert hold.active  # A pre-abort TF cannot restart the action.
        hold.revalidate(now+20, now+20, [now+20]*3,
            fresh=True, action_pending=True)
        assert hold.active  # A result/cancel fence cannot be bypassed.
        hold.revalidate(now+30, now+30, [now+30]*3,
            fresh=True, action_pending=False)
        assert hold.exhausted == (episode == 4)
        assert hold.resumes == min(episode, 3)
    # A permanent gap also exhausts one hold, without repeated result packets
    # or fresh mission heartbeats extending its deadline.
    hold = NavigationSensorHold()
    assert following_failure_status(hold, 1_000_000_000, result_status=6,
        error_code=901, tf_error_code=901) == "STALE"
    for now in range(1_100_000_000, 4_000_000_001, 100_000_000):
        hold.revalidate(now, now, [now, now, 1_000_000_000],
            fresh=False, action_pending=False)
    assert hold.active and hold.exhausted and hold.deadline_ns == 4_000_000_000


def test_following_tf_hold_revokes_old_action_and_same_subject_resumes_with_replay(tmp_path):
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    sink = CaptureSink("following-tf-hold", configuration={"production_control":config})
    hold, order = NavigationSensorHold(), NativeVelocityOrder()
    try:
        def step(tick, guidance=None):
            inputs = _inputs(config, tick, guidance, mode=CommandMode.FOLLOW_PERSON)
            result = control.run_tick(inputs)
            sink.write(ExecutionRecord(inputs, result))
            return result

        step(0)
        first = control._navigation.pending_navigation_request
        active = step(1, _guidance(first, sequence=1))
        assert _layers(active)["L6"].status is NavigationStatus.ACTIVE
        request = control._navigation.pending_navigation_request
        now = request.context.monotonic_ns
        assert order.accept(now, zero=True, standoff=False, action=1, following=True)
        status = following_failure_status(hold, now, result_status=6,
            error_code=901, tf_error_code=901)
        assert status == "STALE"
        held = step(2, _guidance(request, sequence=2,
            status=Nav2NavigationStatus(status), v_mps=0., omega_rad_s=0.,
            target_id=None, target_measurement_ns=None, target_valid_until_ns=None))
        _zero(held)
        assert _layers(held)["L6"].reason == "NAV2_STALE"
        assert not order.accept(now+1, zero=False, standoff=False, action=1, following=True)
        hold.revalidate(now+40_000_000, now+20_000_000, [now+20_000_000]*3,
            fresh=True, action_pending=False)
        assert not hold.active
        request = control._navigation.pending_navigation_request
        assert same_navigation_session(request_packet(first), request_packet(request))
        assert order.accept(now+40_000_000, zero=False, standoff=False, action=2, following=True)
        resumed = step(3, _guidance(request, sequence=3, child_goal_id=4))
        assert _layers(resumed)["L6"].status is NavigationStatus.ACTIVE
        request = control._navigation.pending_navigation_request
        wrong_subject = step(4, _guidance(request, sequence=4, child_goal_id=4,
            target_id="person-2:tracker2"))
        _zero(wrong_subject)
        assert _layers(wrong_subject)["L6"].reason == "NAV2_PERSON_IDENTITY_CHANGED"
    finally:
        control.close()
    capture = sink.finalize("PASS", tmp_path/"follow-tf-hold.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


@pytest.mark.parametrize("revocation", ["stop", "owner_failure", "expired"])
def test_follow_chain_needs_no_l4_person_and_standoff_revocation_replays(tmp_path, monkeypatch, revocation):
    monkeypatch.setattr(TrajectoryRolloutComputer, "compute",
        lambda *args, **kw: pytest.fail("Following ran a V3 rollout"))
    config = _config()
    control = NativeControlComposition(OfflineMotorSink(), config)
    sink = CaptureSink("following-owner", configuration={"production_control":config})
    try:
        def step(tick, guidance=None, *, mode=CommandMode.FOLLOW_PERSON):
            inputs = _inputs(config, tick, guidance, mode=mode)
            result = control.run_tick(inputs)
            sink.write(ExecutionRecord(inputs,result))
            return _layers(result), result
        initial, _ = step(0)
        assert not initial["L4"].obstacle_tracks
        first = control._navigation.pending_navigation_request
        assert first.mode is CommandMode.FOLLOW_PERSON and first.goal is None
        assert first.target_id is None and first.target_measurement_ns is None
        for tick in range(1,9):
            request = control._navigation.pending_navigation_request
            previous, _ = step(tick, _guidance(request,sequence=tick,v_mps=.25))
        request = control._navigation.pending_navigation_request
        zero = _guidance(request,sequence=9,v_mps=0.,omega_rad_s=0.,controlled_stop=True)
        braking, _ = step(9,zero)
        assert braking["L6"].velocity_source is VelocitySource.NAV2
        assert braking["L8"].stop_reason is None and not braking["L9"].motion_revoked
        assert 0 < braking["L9"].allowed_v_mps < previous["L9"].allowed_v_mps
        if revocation == "stop":
            held, result = step(10,zero,mode=CommandMode.STOP)
        elif revocation == "owner_failure":
            failure = replace(zero,status=Nav2NavigationStatus.FAILED,controlled_stop=False,
                command_sequence=10,target_id=None,target_measurement_ns=None,target_valid_until_ns=None)
            held,result = step(10,failure)
        else:
            for tick in range(10,31):
                held,result = step(tick,zero)
        assert held["L9"].motion_revoked
        _zero(result)
    finally:
        control.close()
    capture = sink.finalize("PASS",tmp_path/"follow.json")
    replay = replay_capture(capture,project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


@pytest.mark.parametrize("change", ["person", "worker", "missing_target", "expired_target"])
def test_bound_person_and_worker_cannot_be_replaced_during_a_mission(change):
    config=_config()
    control=NativeControlComposition(OfflineMotorSink(),config)
    try:
        control.run_tick(_inputs(config,0,mode=CommandMode.FOLLOW_PERSON))
        first=control._navigation.pending_navigation_request
        active=control.run_tick(_inputs(config,1,_guidance(first),mode=CommandMode.FOLLOW_PERSON))
        assert _layers(active)["L6"].status is NavigationStatus.ACTIVE
        request=control._navigation.pending_navigation_request
        fields = dict(person=dict(target_id="person-2:tracker1"),worker=dict(worker_generation=11),
            missing_target=dict(target_id=None,target_measurement_ns=None,target_valid_until_ns=None),
            expired_target=dict(produced_ns=first.context.monotonic_ns+1,
                target_measurement_ns=first.context.monotonic_ns-300_000_000,
                target_valid_until_ns=first.context.monotonic_ns+30_000_000,
                valid_until_ns=first.context.monotonic_ns+30_000_000))
        proposal=_guidance(first if change == "expired_target" else request,sequence=2,**fields[change])
        held=control.run_tick(_inputs(config,2,proposal,mode=CommandMode.FOLLOW_PERSON))
        assert _layers(held)["L6"].status is not NavigationStatus.ACTIVE
        _zero(held)
    finally:
        control.close()


def test_core_does_not_require_global_map_or_renew_original_person_measurement():
    config=_config()
    control=NativeControlComposition(OfflineMotorSink(),config)
    try:
        control.run_tick(_inputs(config,0,mode=CommandMode.FOLLOW_PERSON))
        first=control._navigation.pending_navigation_request
        stamp=first.context.monotonic_ns
        proposal=_guidance(first,v_mps=.15,target_measurement_ns=stamp-300_000_000,
            target_valid_until_ns=stamp+50_000_000,valid_until_ns=stamp+50_000_000)
        first_result=control.run_tick(_inputs(config,1,proposal,mode=CommandMode.FOLLOW_PERSON))
        plan=_layers(first_result)["L6"]
        assert plan.motion_validity.valid_until_ns == stamp+50_000_000-1
        assert not plan.motion_validity.localization_requirement.global_position
        control.run_tick(_inputs(config,2,proposal,mode=CommandMode.FOLLOW_PERSON))
        held=control.run_tick(_inputs(config,3,proposal,mode=CommandMode.FOLLOW_PERSON))
        assert _layers(held)["L6"].velocity_target is None
        request=control._navigation.pending_navigation_request
        assert request.goal_id == first.goal_id
        fresh=control.run_tick(_inputs(config,4,_guidance(request,sequence=2),mode=CommandMode.FOLLOW_PERSON))
        assert _layers(fresh)["L6"].status is NavigationStatus.ACTIVE
    finally:
        control.close()


def test_five_hz_behavior_capture_preserves_compact_original_target_lineage():
    from v3.capture_behavior import project_behavior_record, encode_behavior_record
    config=_config()
    control=NativeControlComposition(OfflineMotorSink(),config)
    try:
        control.run_tick(_inputs(config,0,mode=CommandMode.FOLLOW_PERSON))
        request=control._navigation.pending_navigation_request
        proposal=_guidance(request)
        inputs=control.close_inputs(_inputs(config,1,proposal,mode=CommandMode.FOLLOW_PERSON))
        record=ExecutionRecord(inputs,control.run_tick(inputs))
        projected=project_behavior_record(record)
        assert dict(projected.inputs.values)["navigation_input"] is inputs.navigation_input
        encoded=encode_behavior_record(projected)
        lineage=encoded["inputs"]["navigation_input"]["guidance"]
        assert lineage["target_id"] == proposal.target_id
        assert lineage["target_measurement_ns"] == proposal.target_measurement_ns
        assert lineage["target_valid_until_ns"] == proposal.target_valid_until_ns
        assert "samples" not in encoded["inputs"]["raw_devices"]
    finally:
        control.close()
