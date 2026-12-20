"""Optional motorless edge evidence; ROS integration is an explicit CLI run."""
from copy import deepcopy
from pathlib import Path

import pytest

from tools.navigation_simulator.scenario import World,builtin,validate
from tools.navigation_simulator.runtime import Plant,VirtualMotorSink,parameter_overlay
from tools.navigation_simulator.experiments import compare,read_suite
from tools.tuners.r2b4_motion_tuner import resolve_config,PROJECT_ROOT,run_experiment


def test_external_ros_prediction_waits_for_plant_time_without_renewing_measurement():
    from collections import deque
    from types import SimpleNamespace
    from v3.contracts import DataField, DeviceSample, TickContext
    plant = Plant.__new__(Plant)
    plant.pending_local_odometry = deque(maxlen=32)
    plant.local_odometry_sequence = None
    sample = DeviceSample("LOCAL_ODOMETRY", "local_odometry", 4, 100,
        (DataField("estimate_monotonic_ns", 200),))
    plant.local_source = SimpleNamespace(read=lambda _: SimpleNamespace(samples=(sample,)))
    assert plant._local_odometry_samples(TickContext(0, 150)) == ()
    assert plant._local_odometry_samples(TickContext(1, 200)) == (sample,)
    assert sample.captured_monotonic_ns == 100
    assert plant._local_odometry_samples(TickContext(2, 220)) == ()


@pytest.mark.parametrize("direction", (-1, 1))
def test_virtual_x4_first_edge_and_reversal_have_no_confirmation_delay(direction):
    from v3.contracts import DeviceSample
    plant = Plant.__new__(Plant)
    plant.resolved = resolve_config(PROJECT_ROOT, {})
    plant.now_ns, plant.dt_ns = 1_000_000_000, 20_000_000
    plant.encoder_edges = {side: dict(pulse=0, timestamp=None, direction=0, confirmed=0)
                           for side in ("left", "right")}
    row = DeviceSample("ENCODER", "wheel_velocity", 1, plant.now_ns, ())
    for side in ("left", "right"):
        step = getattr(plant.resolved.runtime.sensor_inputs.inputs.encoder_backend, side+"_step_distance_m")
        setattr(plant, side+"_distance", direction*1.25*step)
        setattr(plant, side, direction*.1)
    first = {f.key: f.value for f in plant._encoder_evidence(row).values}
    assert first["left_confirmed_direction"] == direction
    edge = first["left_last_accepted_edge_timestamp_ns"]
    plant.now_ns += plant.dt_ns
    unchanged = {f.key: f.value for f in plant._encoder_evidence(row).values}
    assert unchanged["left_last_accepted_edge_timestamp_ns"] == edge
    for side in ("left", "right"):
        setattr(plant, side+"_distance", 0.)  # a single count in reverse
        setattr(plant, side, -direction*.1)
    reversed_edge = {f.key: f.value for f in plant._encoder_evidence(row).values}
    for side in ("left", "right"):
        assert reversed_edge[side+"_confirmed_direction"] == -direction
        assert reversed_edge[side+"_last_accepted_edge_direction"] == -direction
        assert reversed_edge[side+"_last_accepted_edge_timestamp_ns"] > edge


def test_shutdown_timeout_still_terminates_other_owned_groups_and_closes_logs(monkeypatch):
    import signal
    import subprocess
    from types import SimpleNamespace
    from tools.navigation_simulator.runtime import Stack
    signals, closed = [], []
    def wait_hung(**kwargs):
        raise subprocess.TimeoutExpired("unreaped child", kwargs["timeout"])
    stack = Stack.__new__(Stack)
    stack.children = {"other": SimpleNamespace(pid=10, wait=lambda **_: 0),
                      "hung": SimpleNamespace(pid=11, wait=wait_hung)}
    stack.vision_server = SimpleNamespace(stop=lambda: None)
    stack.logs = [SimpleNamespace(close=lambda: closed.append("log"))]
    stack.lock = SimpleNamespace(close=lambda: closed.append("lock"))
    monkeypatch.setattr("tools.navigation_simulator.runtime.os.killpg",
        lambda pid, sig: signals.append((pid, sig)))
    with pytest.raises(subprocess.TimeoutExpired):
        stack.close()
    assert all((pid, signal.SIGTERM) in signals and (pid, signal.SIGKILL) in signals
               for pid in (10, 11))
    assert closed == ["log", "lock"]


def test_source_snapshot_tracks_ros_edge_goal_policy_and_bridge(tmp_path, monkeypatch):
    import v3.replay
    from tools.navigation_simulator.evidence import source_snapshot
    monkeypatch.setattr(v3.replay, "_source_first_paths", lambda root: ())
    paths = ("r2b4_navigation/navigation_bridge.py", "r2b4_navigation/room_cruise.py",
             "r2b4_orchestration/skill_observation.py")
    for name in paths:
        path = tmp_path/name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("original edge\n")
    original = source_snapshot(tmp_path)
    for name in paths:
        path = tmp_path/name
        path.write_text("changed edge\n")
        changed = source_snapshot(tmp_path)
        assert changed["sha256"] != original["sha256"]
        assert changed["files"][name] != original["files"][name]
        path.write_text("original edge\n")


@pytest.mark.parametrize("translation,heading,continuous,discontinuity", [
    ("GOOD", "GOOD", True, False), ("DEGRADED", "GOOD", True, False),
    ("LOST", "GOOD", True, False), ("GOOD", "LOST", True, False),
    ("GOOD", "GOOD", False, False), ("GOOD", "GOOD", True, True),
])
@pytest.mark.parametrize("state_ns", [None, 2_000_000_000])
def test_simulator_slam_odometry_matches_production_export(translation, heading, continuous, discontinuity, state_ns):
    from collections import deque
    from v3.adapters.process_lidar_port import ProcessLidarPort
    from v3.contracts import (GLOBAL_FRAME_ID, LOCAL_FRAME_ID, LocalizationQuality,
        Pose2D, QualityState, RobotEstimate, TickContext)
    from tools.navigation_simulator.runtime import slam_odometry
    quality = LocalizationQuality(local_translation=QualityState(translation),
        heading=QualityState(heading), local_pose_continuous=continuous,
        pose_discontinuity=discontinuity, generation=4)
    estimate = RobotEstimate(TickContext(8, 2_040_000_000), GLOBAL_FRAME_ID,
        100., 200., 1., 0., 0., (0.,)*25,
        local_pose=Pose2D(LOCAL_FRAME_ID, 1., 2., .3),
        global_pose=Pose2D(GLOBAL_FRAME_ID, 100., 200., 1.),
        map_to_odom=Pose2D(GLOBAL_FRAME_ID, 99., 198., .7), localization_quality=quality,
        local_state_monotonic_ns=state_ns)
    port = ProcessLidarPort.__new__(ProcessLidarPort)
    port._stopped, port._slam_active, port._slam_enabled = False, True, True
    port._pending_slam_odometry = deque(maxlen=1)
    port.publish_slam_odometry(estimate)
    packet = slam_odometry(estimate, 1, 2)
    assert (packet.tick_id, packet.monotonic_ns, packet.generation,
        packet.x_m, packet.y_m, packet.yaw_rad,
        packet.local_translation_valid, packet.heading_valid) == port._pending_slam_odometry[-1]


def test_world_uses_offset_rectangular_body_and_obstacle_motion():
    scene=builtin("moving_obstacle")
    scene["walls"]=[[1.5,-.5,1.6,.5]]
    world=World(validate(scene),(-.1,.26,-.18,.18))
    assert world.ray(0,0,0,0)==pytest.approx(1.5)
    assert world.clearance(1.3,0,0,0)==0
    assert world.clearance(0,0,0,0)>0
    assert world.circles(10)[0]["y_m"]==pytest.approx(0)
    assert world.circles(-10) == world.circles(0)
    # Rotating the off-center rectangle changes its wall clearance.
    assert world.clearance(0,1.7,0,0)>world.clearance(0,1.7,1.5707963267948966,0)


def test_dynamic_world_clock_excludes_variable_ros_startup():
    plant = Plant.__new__(Plant)
    plant.now_ns = 30_000_000_000
    plant.environment_started_ns = None
    assert plant.environment_elapsed_s() == 0.
    plant.environment_started_ns = plant.now_ns
    plant.now_ns += 500_000_000
    assert plant.environment_elapsed_s() == .5


def test_person_occlusion_preserves_physical_obstacle_and_camera_measurement_time():
    from tools.navigation_simulator.runtime import SyntheticVision
    scene = builtin("follow_person")
    scene["person"]["occlusion_s"] = [[.4, .8]]
    scene = validate(scene)
    plant = Plant.__new__(Plant)
    plant.scenario = scene
    plant.world = World(scene, (-.1, .26, -.18, .18))
    plant.resolved = resolve_config(PROJECT_ROOT)
    plant.config = plant.resolved.runtime.composition.live_control.control
    plant.environment_started_ns = plant.now_ns = 1_000_000_000
    plant.tick = 0
    plant.x = plant.y = plant.yaw = 0.
    plant.vision_owner = SyntheticVision()
    assert plant._additional_samples(None) == ()  # no V3 person samples
    first = plant.vision_owner.latest
    assert first["detections"]
    plant.tick, plant.now_ns = 1, 1_020_000_000
    assert plant._additional_samples(None) == ()
    assert plant.vision_owner.latest is first  # no restamping
    plant.tick, plant.now_ns = 25, 1_500_000_000
    plant._additional_samples(None)
    hidden = plant.vision_owner.latest
    assert not hidden["detections"]
    x, y = plant.world.person_position(.5)
    assert plant.world.clearance(x, y, 0., .5) < 0
    plant.tick, plant.now_ns = 50, 2_000_000_000
    plant._additional_samples(None)
    visible = plant.vision_owner.latest
    assert visible["detections"]
    assert visible["measurement_monotonic_ns"] > hidden["measurement_monotonic_ns"] > first["measurement_monotonic_ns"]
    scene["walls"] = [[.7, -.5, .8, .5]]
    plant.world = World(scene, (-.1, .26, -.18, .18))
    plant._additional_samples(None)
    assert not plant.vision_owner.latest["detections"]


def test_follow_scenarios_require_explicit_person_and_valid_occlusion_intervals():
    for name in ("follow_person", "follow_person_occluded"):
        scene = builtin(name)
        assert validate(scene) == scene
    scene = builtin("follow_person")
    scene["person"]["occlusion_s"] = [[2., 4.], [3., 5.]]
    with pytest.raises(ValueError, match="ordered, disjoint"):
        validate(scene)
    scene = builtin("follow_person")
    scene["behavior"] = "roomcruise"
    with pytest.raises(ValueError, match="person requires"):
        validate(scene)


def test_stopping_person_keeps_the_same_camera_and_collision_body():
    scene = builtin("follow_person")
    scene["person"]["stop_s"] = 3.
    world = World(validate(scene), (-.1, .26, -.18, .18))
    assert world.person_position(2.) != world.person_position(3.)
    assert world.person_position(3.) == world.person_position(8.)
    x, y = world.person_position(8.)
    assert world.clearance(x, y, 0., 8.) < 0
    scene["person"]["stop_s"] = -1.
    with pytest.raises(ValueError, match="person.stop_s"):
        validate(scene)


def test_wall_union_clearance_matches_independent_single_wall_queries():
    import math
    import random
    scene = builtin("room")
    scene["walls"] = [[1., -.8, 1.2, .6], [-.8, .6, -.6, 1.5], [2., -1., 2.5, 1.]]
    bounds = (-.1, .26, -.18, .18)
    union = World(scene, bounds)
    singles = [World({**scene, "walls": [box]}, bounds) for box in scene["walls"]]
    randomizer = random.Random(73)
    for _ in range(200):
        pose = (randomizer.uniform(-1., 2.), randomizer.uniform(-1., 1.5),
            randomizer.uniform(-math.pi, math.pi), 0.)
        assert union.clearance(*pose) == pytest.approx(min(w.clearance(*pose) for w in singles), abs=1e-12)


def test_unknown_interface_and_unsafe_ros_overrides_are_rejected():
    scene=builtin()
    with pytest.raises(ValueError):
        validate({**scene,"invented_sensor_contract":True})
    with pytest.raises(ValueError):
        validate({**scene,"faults":[{"kind":"process_exit","target":"robot_runtime","start_s":0.1}]})
    with pytest.raises(ValueError):
        parameter_overlay({"robot_radius":.3},{"robot_radius":.05})
    with pytest.raises(ValueError):
        parameter_overlay({"plugin":"real"},{"plugin":"fake"})
    assert parameter_overlay({"weight":2.},{"weight":3.})=={"weight":3.}


def test_navigation_endurance_duration_does_not_expand_skill_experiment_budget():
    from r2b4_orchestration.motion_simulation import motion_scenario
    assert validate({**builtin("explore"), "duration_s": 120.})["duration_s"] == 120.
    with pytest.raises(ValueError):
        validate({**builtin("explore"), "duration_s": 120.01})
    with pytest.raises(ValueError):
        motion_scenario({"duration_s": 31.})


@pytest.mark.parametrize("late_failure", [None, "MISMATCH", "BLOCKED", "EMPTY_SCOPE", "OTHER_CAPTURE"])
def test_partitioned_replay_never_hides_a_failed_or_uncompared_tail(tmp_path, monkeypatch, late_failure):
    from types import SimpleNamespace
    import v3.mcap_reader
    import v3.mcap_replay_bridge  # Bind its native reader before the test double.
    import v3.replay
    from tools.navigation_simulator.evidence import _replay_windows, file_hash
    source = tmp_path/"capture.mcap"
    source.write_bytes(b"test authority")
    class Reader:
        def __init__(self, path):
            pass
        def iter_messages(self, **kwargs):
            return (SimpleNamespace(sequence=i, data=b"tick") for i in range(1003))
    def native(path, *, project_root, selection):
        start, end = selection.start_tick_id, selection.end_tick_id
        tail = end == 1002
        status = late_failure if tail and late_failure in {"MISMATCH", "BLOCKED"} else "MATCH"
        count = 0 if tail and late_failure == "EMPTY_SCOPE" else end-start+1
        return dict(status=status, capture=dict(sha256="other" if tail and late_failure=="OTHER_CAPTURE" else file_hash(source)),
            scope=dict(resolved=dict(first_tick_id=start, last_tick_id=end, tick_count=count)),
            determinism=dict(selected_tick_count=count))
    class Batch:
        def __init__(self, path, **kwargs):
            self.reader = Reader(path)
            self.final_event = {"captured_tick_count": 1003}
            self.authority_sha256 = file_hash(source)
        def __enter__(self):
            return self
        def __exit__(self, *args):
            pass
        def run(self, window):
            return native(source, project_root=PROJECT_ROOT, selection=SimpleNamespace(
                start_tick_id=window.requested_start_tick_id, end_tick_id=window.requested_end_tick_id))
    monkeypatch.setattr(v3.mcap_replay_bridge, "ReplayBatch", Batch)
    result = _replay_windows(source, PROJECT_ROOT, tmp_path/"replay.json")
    assert (result["status"] == "MATCH") is (late_failure is None)
    invalid_scope = late_failure in {"EMPTY_SCOPE", "OTHER_CAPTURE"}
    assert result["selected_tick_count"] == (1000 if invalid_scope else 1003)
    if not invalid_scope:
        assert result["windows"][-1]["end_tick_id"] == 1002
    assert result["continuous_state_comparison"] is False


def test_real_v3_sensor_edge_preserves_delayed_lineage_without_truth_fix(tmp_path):
    from v3.adapters.slam_toolbox_transport import SlamLocalizationReceiver
    from v3.composition.native_control import NativeControlComposition
    from types import SimpleNamespace
    resolved=resolve_config(PROJECT_ROOT)
    config=resolved.runtime.composition.live_control.control
    sink=VirtualMotorSink()
    composition=NativeControlComposition(sink,config)
    records=[]
    scene=builtin()
    sender=SimpleNamespace(receive=lambda:())
    receiver=SlamLocalizationReceiver(1,500_000_000)
    plant=Plant(scene,config,composition,sink,tmp_path,1_000_000_000,lambda record,scan:records.append(record),lambda *args:None,
        world=World(scene,resolved.lidar.safety_body_bounds_m),resolved=resolved,sender=sender,receiver=receiver,
        local_perception_config=resolved.runtime.sensor_inputs.inputs.lidar_source)
    try:
        plant.step()
        first={row.kind:row for row in records[-1].inputs.raw_devices.samples}
        assert "lidar_pose" not in first and "lidar_relative_motion" not in first
        safety={field.key:field.value for field in first["lidar_safety_clearance"].values}
        assert safety["clearance_basis"]==config.lidar_safety.clearance_basis
        measured=first["lidar_local_points"].captured_monotonic_ns
        sequence=first["lidar_local_points"].sequence
        plant.faults={"lidar_drop"}
        for _ in range(20):
            plant.step()
        latest={row.kind:row for row in records[-1].inputs.raw_devices.samples}
        assert latest["lidar_local_points"].captured_monotonic_ns==measured
        assert latest["lidar_local_points"].sequence==sequence
        assert sink.last.left_output==sink.last.right_output==0
        # The bounded sink retains one command rather than a growing history.
        assert sink.write_count==len(records)
        # Moving hidden truth while freezing the measured rays must not invent
        # a relative displacement. The production scan matcher owns the result.
        plant.faults.clear()
        rays = plant._ray_ranges()
        plant._ray_ranges = lambda: rays
        plant.x += .3
        for _ in range(5):
            plant.step()
        latest = {row.kind: row for row in records[-1].inputs.raw_devices.samples}
        relative = latest["lidar_relative_motion"]
        fields = {field.key: field.value for field in relative.values}
        assert abs(fields["dx_m"]) < 1e-6 and abs(fields["dy_m"]) < 1e-6
        assert fields["start_ns"] < relative.captured_monotonic_ns
        assert relative.captured_monotonic_ns > measured
        saved_status = plant.status
        plant.local_source = SimpleNamespace(send=lambda _: True,
            read=lambda _: SimpleNamespace(samples=()))
        plant.status = {"estimate": {"local_state_monotonic_ns": relative.captured_monotonic_ns-1}}
        assert not any(s.kind == "lidar_relative_motion" for s in plant._filter_samples(()))
        plant.status["estimate"]["local_state_monotonic_ns"] += 1
        admitted = next(s for s in plant._filter_samples(()) if s.kind == "lidar_relative_motion")
        assert admitted == relative  # original interval, source sequence and measurement time
        plant.local_source, plant.status = None, saved_status
        plant.left = plant.right = .149
        plant.left_distance = plant.right_distance = .01
        plant.step()
        latest = {row.kind: row for row in records[-1].inputs.raw_devices.samples}
        wheel = {field.key: field.value for field in latest["wheel_velocity"].values}
        edge = wheel["left_last_accepted_edge_timestamp_ns"]
        assert edge <= plant.now_ns and wheel["left_last_accepted_edge_direction"] == 1
        assert wheel["left_confirmed_direction"] == 1
        plant.left = plant.right = 0.
        for _ in range(10):
            plant.step()
        latest = {row.kind: row for row in records[-1].inputs.raw_devices.samples}
        wheel = {field.key: field.value for field in latest["wheel_velocity"].values}
        assert wheel["left_last_accepted_edge_timestamp_ns"] == edge
    finally:
        composition.close()
    # Persist a real sampled capture and prove that native replay refuses it.
    from v3_process_runtime import McapCaptureSession
    from v3.mcap_capture import McapCaptureConfig
    from tools.navigation_simulator.evidence import replay
    session=McapCaptureSession("sampled",tmp_path/"sampled.mcap",configuration={"production_control":config},
        config=McapCaptureConfig(mode="append_only",tick_sample_hz=5))
    session.start()
    for record in records:
        session.observe(record)
    capture=session.finalize(SimpleNamespace(status=0))
    blocked=replay(capture,PROJECT_ROOT,tmp_path/"sampled_replay.json")
    assert blocked["status"]=="BLOCKED" and "CAPTURE_INCOMPLETE" in blocked["reason"]


def test_direct_mcap_analysis_replay_and_corruption_fail_closed(tmp_path):
    from tools.navigation_simulator.evidence import analyze,replay,scenario_from_mcap
    resolved=resolve_config(PROJECT_ROOT)
    trial=run_experiment(resolved,"straight",tmp_path/"source",scenario={
        "kind":"differential_drive","behavior":"motion","duration_s":.12,"goal":{"x_m":.2,"y_m":0.}},replay=True)
    report=tmp_path/"report"
    report.mkdir()
    result=analyze(trial["capture"],PROJECT_ROOT,report)
    assert result["status"]=="PASS" and result["replay_eligible"]
    assert result["measurements"]["sample_count"]>0
    assert set(result["reports"]) == {"navigation", "navigation_root_cause", "motion_performance"}
    assert result["mcap"]["source"]["path"] == str(Path(trial["capture"]).resolve())
    assert not (report / "evidence").exists()
    assert replay(trial["capture"],PROJECT_ROOT,report/"replay.json")["status"]=="MATCH"
    with pytest.raises(ValueError,match="SCENARIO_BLOCKED"):
        scenario_from_mcap(trial["capture"])
    capture=Path(trial["capture"])
    broken=tmp_path/"broken.mcap"
    payload=bytearray(capture.read_bytes())
    payload[len(payload)//2]^=1
    broken.write_bytes(payload)
    rejected=tmp_path/"rejected"
    rejected.mkdir()
    try:
        result=analyze(broken,PROJECT_ROOT,rejected,compile_reports=False)
    except RuntimeError:
        pass  # Native reader can reject malformed structure before inspection.
    else:
        assert result["status"]=="BLOCKED"


def _result():
    return {"schema":"R2B4_LOCAL_NAVIGATION_RESULT_V1","backend":"production_v3_slam_nav2",
            "scenario_sha256":"same","source_sha256":"old","status":"PASS","physical_output":False,
            "final_stop":True,"replay":{"status":"MATCH"},"scenario":builtin(),
            "metrics":{"goal_error_m":.01,"active_duration_s":10.,"collision_count":0,"path_length_m":1.}}


def test_comparison_never_rewards_a_short_failed_or_unpaired_run():
    baseline=_result()
    current=deepcopy(baseline)
    current["status"]="FAIL"
    current["metrics"]["active_duration_s"]=.1
    assert compare(baseline,current)["status"]=="REGRESSED"
    current=deepcopy(baseline)
    current["scenario_sha256"]="different"
    assert compare(baseline,current)["status"]=="INCONCLUSIVE"
    current=deepcopy(baseline)
    current["source_sha256"]="new"
    assert compare(baseline,current)["status"]=="UNCHANGED"
    current["replay"]["status"]="BLOCKED"
    assert compare(baseline,current)["status"]=="INCONCLUSIVE"


def test_default_search_has_independent_geometry():
    suite=read_suite(None)
    assert suite["train"][0]["room"]!=suite["holdout"][0]["room"]


def _complete_result():
    result=_result()
    result.update(virtual_body_stopped=True,failures=[],termination="GOAL_COMPLETE")
    result["metrics"].update(active_samples=100,goal_reached=True,longest_stationary_s=.1,unique_coverage_cells=4)
    return result


def test_tuning_rejects_truncated_evidence_and_does_not_reward_loops():
    from tools.navigation_simulator.experiments import safe_evidence,score
    result=_complete_result()
    assert safe_evidence(result)
    result.update(termination="DURATION_REACHED")
    result["metrics"].update(active_duration_s=.02,active_samples=1)
    assert not safe_evidence(result)
    first=_complete_result()
    first["scenario"]["behavior"]="roomcruise"
    second=deepcopy(first)
    second["metrics"]["path_length_m"]*=100
    assert score(first)==score(second)


def test_autotune_freezes_train_winner_before_holdout_and_never_reselects(tmp_path,monkeypatch):
    from tools.navigation_simulator import runtime
    from tools.navigation_simulator.experiments import search
    calls=[]
    def measure(root,directory,scene,*,domain,overlay=None):
        result=_complete_result()
        result["scenario"]=scene
        result["scenario_sha256"]="train" if "train" in directory.parts else "holdout"
        variant=overlay.get("vezerles",{}).get("layers",{}).get("motion_realization",{}).get("heading_gain") if overlay else None
        calls.append(("holdout" if "holdout" in directory.parts else "train",variant))
        if variant is not None:
            result["metrics"]["active_duration_s"]=8 if variant==1.1 else 6
        if "holdout" in directory.parts and variant is not None:
            result.update(status="FAIL",termination="DURATION_REACHED",failures=["TRUTH_GOAL_NOT_REACHED"])
            result["metrics"].update(active_duration_s=scene["duration_s"],goal_reached=False)
        return result
    monkeypatch.setattr(runtime,"run",measure)
    patches=[{"vezerles":{"layers":{"motion_realization":{"heading_gain":value}}}} for value in (1.1,1.2)]
    result=search(PROJECT_ROOT,tmp_path,read_suite(None),patches)
    assert result["frozen_train_winner"]==1 and result["best_index"] is None
    assert calls==[("train",None),("train",1.1),("train",1.2),("holdout",None),("holdout",1.2)]
    assert not (tmp_path/"best_override.json").exists()


def test_following_crash_scope_preserves_navigation_process_checks(monkeypatch):
    import signal
    from types import SimpleNamespace
    from tools.navigation_simulator.runtime import Stack
    stack = Stack.__new__(Stack)
    stack.children = {'following_server': SimpleNamespace(pid=123)}
    stack.expected_exits = set()
    signals = []
    monkeypatch.setattr('tools.navigation_simulator.runtime.os.killpg', lambda pid, sig: signals.append((pid, sig)))
    stack.fault({'kind': 'process_exit', 'target': 'following_server'}, True)
    assert signals == [(123, signal.SIGTERM)]
    assert stack.expected_exits == {'following_server', 'following_bridge', 'following_lifecycle_manager'}
    assert not {'bridge', 'controller_server', 'planner_server', 'lifecycle_manager'} & stack.expected_exits


def test_face_scenario_uses_external_person_and_default_5hz_capture():
    from tools.navigation_simulator.scenario import builtin, validate
    from tools.navigation_simulator.__main__ import parser
    face = builtin("face_person")
    assert face["behavior"] == "faceperson" and face["person"]["y_m"] > 0
    assert validate(face) == face
    args = parser().parse_args(["simulate", "--scenario", "face_person"])
    assert args.capture_hz == 5


def test_virtual_low_score_proposals_remain_separate_from_presence():
    from tools.navigation_simulator.runtime import SyntheticVision
    scene = builtin("follow_person")
    scene["person"]["confidence_s"] = [[.2, 1., .3]]
    scene = validate(scene)
    plant = Plant.__new__(Plant)
    plant.scenario = scene
    plant.world = World(scene, (-.1, .26, -.18, .18))
    plant.resolved = resolve_config(PROJECT_ROOT)
    plant.config = plant.resolved.runtime.composition.live_control.control
    plant.environment_started_ns = 1_000_000_000
    plant.now_ns = 1_500_000_000
    plant.tick = 25
    plant.x = plant.y = plant.yaw = 0.
    plant.vision_owner = SyntheticVision()
    plant._additional_samples(None)
    snapshot = plant.vision_owner.latest
    assert not snapshot["detections"] and not snapshot["projections"]
    assert snapshot["tracking_candidates"][0]["confidence"] == .3
    assert len(snapshot["tracking_projections"]) == 1
    assert snapshot["measurement_monotonic_ns"] == plant.now_ns
    scene["person"]["confidence_s"] = [[.1, .5, .3], [.4, .6, .3]]
    with pytest.raises(ValueError, match="ordered and disjoint"):
        validate(scene)
