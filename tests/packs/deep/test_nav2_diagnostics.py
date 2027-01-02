"""Passive ROS evidence keeps source lineage and distinguishes rates from stops."""
from dataclasses import replace
import json
import math
import time
from types import SimpleNamespace as NS

from v3.capture_behavior import encode_behavior_record, project_behavior_record
from v3.contracts import GLOBAL_FRAME_ID, LOCAL_FRAME_ID
from v3.mcap_capture import EVENT_TOPIC, TICK_TOPIC, McapCaptureConfig
from v3.mcap_reader import McapReader
from v3.nav2_diagnostics import (
    NAV2_OBSERVATION_SCHEMA, NAV2_OBSERVATION_TOPIC, Nav2ObservationSampler, Nav2Telemetry,
)
from v3.process_sidecars import ProcessMcapCaptureSession
from v3.runtime_performance import RuntimeTimingAccumulator


def command(v=.1, omega=0.):
    return NS(twist=NS(linear=NS(x=v), angular=NS(z=omega)))


def observation(helper, now, *, tf_ns=None, pose=(0., 0., 0.)):
    return helper.snapshot(now, scan_ns=now, odom_ns=now,
        tf_ns=now if tf_ns is None else tf_ns, active=True, robot_pose=pose,
        state={"state": "RUNNING", "mission_id": "test", "selected_goal": [1., 0., None]})


def helper():
    return Nav2Telemetry(10, 0, body_bounds_m=(-.10, .26, -.18, .18), lidar_xy_m=(-.005, 0.))


def test_fixed_navigation_result_preserves_failure_and_cancel_lineage_in_bounded_history():
    telemetry = helper()
    request = dict(mission_id="return-mission", goal_id="origin", mode="NAVIGATE")
    for index in range(10):
        telemetry.observe_action_result(1_000_000_000+index,
            NS(status=6, result=NS(error_code=102, error_msg="TF failure")),
            request=request, action_kind="NAVIGATE", action_generation=index,
            child_goal_id=20+index, cancel_requested=False)
    telemetry.observe_action_result(1_100_000_000,
        NS(status=5, result=NS(error_code=0, error_msg="cancelled")),
        request=request, action_kind="NAVIGATE", action_generation=10,
        child_goal_id=30, cancel_requested=True)
    row = observation(telemetry, 1_200_000_000)
    assert row["action_result_count"] == 11 and len(row["action_results"]) == 8
    assert row["navigation_error_count"] == 10
    assert row["navigation_errors"][-1]["code"] == 102
    failure, cancelled = row["action_results"][-2:]
    assert failure == dict(measurement_monotonic_ns=1_000_000_009,
        mission_id="return-mission", goal_id="origin", mode="NAVIGATE",
        action_kind="NAVIGATE", action_generation=9, child_goal_id=29,
        status=6, code=102, message="TF failure", cancel_requested=False)
    assert cancelled["mission_id"] == "return-mission" and cancelled["child_goal_id"] == 30
    assert cancelled["status"] == 5 and cancelled["cancel_requested"] is True
    hold = dict(episodes=4, resumes=3, exhausted=True)
    row = telemetry.snapshot(1_200_000_000, scan_ns=1_100_000_000,
        odom_ns=1_000_000_000, tf_ns=1_000_000_000, active=True, robot_pose=None,
        state={"sensor_hold": hold})
    assert row["sensor_hold"] == hold


def test_callback_latency_separates_scan_production_dds_and_executor_without_retiming():
    telemetry = helper()
    epoch = 1_700_000_000_000_000_000
    telemetry.observe_callback("scan", 1_000_000_000, 1_200_000_000,
        NS(source_timestamp=epoch+1_080_000_000, received_timestamp=epoch+1_085_000_000),
        wall_ns=epoch+1_200_000_000)
    row = observation(telemetry, 1_210_000_000)["callback_latency"]["scan"]
    assert row["last"] == dict(measurement_ns=1_000_000_000, callback_ns=1_200_000_000,
        measurement_ros_ns=1_000_000_000, callback_wall_ns=epoch+1_200_000_000,
        dds_sent_ns=1_080_000_000, dds_received_ns=1_085_000_000,
        measurement_age_ns=200_000_000, measurement_to_send_ns=80_000_000,
        dds_transport_ns=5_000_000, callback_queue_ns=115_000_000, dds_timestamp_valid=True)
    assert row["callback_queue_ns"]["max"] == 115_000_000
    # Current wall/monotonic offset, including a corrected epoch clock.
    telemetry.observe_callback("command", 2_000_000_000, 2_050_000_000,
        {"source_timestamp": epoch+12_000_000_000, "received_timestamp": epoch+12_001_000_000},
        wall_ns=epoch+12_050_000_000)
    assert telemetry.callback_latency()["command"]["last"]["callback_queue_ns"] == 49_000_000
    assert telemetry.command_count == 0
    assert telemetry.scan is None
    for index in range(100):
        telemetry.observe_callback("odometry", 3_000_000_000+index, 3_100_000_000+index,
            NS(source_timestamp=0, received_timestamp=0), wall_ns=epoch+3_100_000_000+index)
    bounded = telemetry.callback_latency()["odometry"]
    assert bounded["count"] == bounded["capacity"] == 64
    assert bounded["last"]["measurement_ns"] == 3_000_000_099
    assert not bounded["last"]["dds_timestamp_valid"]
    assert bounded["dds_transport_ns"] == {"count": 0, "max": None, "p95": None}


def test_controller_errors_are_bounded_and_transform_headroom_is_not_measurement_age():
    telemetry = helper()
    for index in range(20):
        telemetry.observe_ros_error(NS(level=40, name="RPPPathHandler",
            msg="Exception in transformPose: future extrapolation", stamp=NS(sec=1, nanosec=index)),
            1_100_000_000+index)
    telemetry.observe_ros_error(NS(level=30, name="controller_server", msg="rate warning"), 1_200_000_000)
    telemetry.observe_ros_error(NS(level=30, name="controller_server",
        msg="RegulatedPurePursuitController detected collision ahead!",
        stamp=NS(sec=1, nanosec=24)), 1_200_000_000)
    telemetry.observe_ros_error(NS(level=40, name="controller_server", msg="Collision ahead",
        stamp=NS(sec=1, nanosec=25)), 1_200_000_000)
    transform = {"map_to_odom_head_ns": 900_000_000, "odom_headroom_ns": -100_000_000}
    row = telemetry.snapshot(1_200_000_000, scan_ns=1_100_000_000,
        odom_ns=1_000_000_000, tf_ns=1_000_000_000, active=True, robot_pose=None,
        state={"transform_observation": transform})
    assert row["transforms"] == transform
    assert row["sensor_age_ns"]["scan"] == 100_000_000
    assert row["controller_error_counts"] == {"TF_ERROR": 20, "COLLISION": 2}
    assert len(row["controller_errors"]) == 16
    assert row["controller_errors"][-2]["level"] == 30
    assert row["controller_errors"][-1]["measurement_monotonic_ns"] == 1_000_000_025


def test_mppi_raw_proposal_retains_source_time_separate_from_projected_command():
    telemetry = helper()
    telemetry.observe_raw_command(command(.25, .6), 1_000_000_000, 1_010_000_000)
    telemetry.observe_command(command(.25, .4), 1_000_000_000, 1_020_000_000)
    row = observation(telemetry, 1_100_000_000)
    assert row["mppi_raw_command"] == {"measurement_monotonic_ns": 1_000_000_000,
        "v_mps": .25, "omega_rad_s": .6}
    assert row["mppi_raw_command_count"] == 1
    telemetry.observe_raw_command(command(math.nan), 1_050_000_000, 1_060_000_000)
    assert observation(telemetry, 1_200_000_000)["mppi_raw_command"] == row["mppi_raw_command"]


def test_map_path_and_scan_alignment_are_bounded_and_use_measurement_time():
    telemetry = helper()
    now = 2_000_000_000
    grid = NS(header=NS(frame_id=GLOBAL_FRAME_ID), info=NS(width=100, height=100,
        resolution=.05, origin=NS(position=NS(x=-2.5, y=-2.5),
            orientation=NS(x=0., y=0., z=0., w=1.))), data=[0]*10000)
    # One return ends in an occupied neighbour of its scan-time transformed cell.
    grid.data[50*100+70] = 100
    telemetry.observe_map(grid, now-100_000_000, "slam")
    telemetry.observe_map(grid, now-100_000_000, "global_costmap")
    telemetry.observe_scan(NS(ranges=[1.005], angle_min=0., angle_increment=.1,
        range_min=.08, range_max=8.), now)
    telemetry.scan_map_pose = (now, (0., 0., 0.))
    path = NS(header=NS(frame_id=GLOBAL_FRAME_ID), poses=[
        NS(pose=NS(position=NS(x=float(i), y=0.))) for i in range(1000)])
    telemetry.observe_path(path, now)
    row = observation(telemetry, now)
    assert len(row["global_costmap_window"]["cells"]) <= 41*41
    assert row["global_costmap_window"]["measurement_monotonic_ns"] == now-100_000_000
    assert row["path"]["points"][0] == [0., 0.]
    assert row["path"]["points"][-1] == [999., 0.]
    assert len(row["path"]["points"]) == 32 and row["path"]["truncated"]
    assert row["scan_map_alignment"]["occupied_neighbour_ratio"] == 1.
    telemetry.scan_map_pose = (now-1, (0., 0., 0.))
    assert not observation(telemetry, now)["scan_map_alignment"]["available"]
    assert len(json.dumps(row)) < 16384


def test_recovery_events_keep_source_identity_and_explicit_truncation():
    telemetry = helper()
    telemetry.observe_recovery(NS(event_log=[NS(node_name="BackUpThenTurn" if i == 63 else "Spin", uid=i,
        timestamp=NS(sec=1, nanosec=i), previous_status="IDLE", current_status="RUNNING")
        for i in range(100)]), 2_000_000_000)
    recovery = observation(telemetry, 2_000_000_000)["recovery"]
    assert recovery["event_count"] == 64 and len(recovery["events"]) == 16
    assert recovery["source_events_truncated"] == 36
    assert recovery["events"][-1]["node_uid"] == 63
    assert recovery["events"][-1]["node"] == "BackUpThenTurn"
    assert recovery["events"][-1]["bt_event_timestamp_ns"] == 1_000_000_063


def test_local_costmap_keeps_its_odom_frame_and_distinguishes_inflation_from_obstacles():
    telemetry = helper()
    now = 2_000_000_000
    grid = NS(header=NS(frame_id=LOCAL_FRAME_ID), info=NS(width=60, height=60,
        resolution=.05, origin=NS(position=NS(x=8.5, y=-1.5),
            orientation=NS(x=0., y=0., z=0., w=1.))), data=[0]*3600)
    grid.data[:5] = [-1, 1, 65, 98, 99]
    grid.data[30*60+30] = 100
    telemetry.observe_map(grid, now-200_000_000, "local_costmap")
    telemetry.local_pose = (now-100_000_000, (10., 0., 0.))
    row = observation(telemetry, now, pose=(100., 100., 0.))
    summary = row["maps"]["local_costmap"]
    assert summary["encoding"] == "nav2_costmap_occupancy_grid"
    assert summary["age_ns"] == 200_000_000
    assert summary["inflated_cells"] == 3 and summary["inscribed_cells"] == 1
    assert summary["lethal_cells"] == 1 and summary["unknown_cells"] == 1
    assert summary["occupied_cells"] == 4  # Legacy >=65 also includes inflation.
    assert summary["occupied_cells_semantics"] == "legacy_ge_65_includes_inflation"
    assert sum(summary[key] for key in ("free_cells", "inflated_cells", "inscribed_cells",
        "lethal_cells", "unknown_cells")) == summary["cell_count"]
    window = row["local_costmap_window"]
    assert window["frame_id"] == LOCAL_FRAME_ID and window["robot_pose_in_frame"] == [10., 0., 0.]
    assert window["pose_measurement_monotonic_ns"] == now-100_000_000
    assert window["origin_x_m"] == 9.0 and window["robot_in_bounds"]
    assert window["window_truncated"] and len(window["cells"]) == 41*41
    assert window["cells"][20*41+20] == 100


def test_terminal_observation_preserves_last_lifecycle_reply_as_historical():
    telemetry = helper()
    telemetry.observe_diagnostics(NS(header=NS(stamp=NS(sec=1, nanosec=0)),
        status=[NS(name="manager", level=0, message="Managed nodes are active",
            hardware_id="Nav2", values=[])]), 1_000_000_000)
    row = telemetry.snapshot(2_400_000_000, scan_ns=1_000_000_000,
        odom_ns=1_000_000_000, tf_ns=1_000_000_000, active=False, robot_pose=None,
        state={"state": "STOPPED", "lifecycle_status": {"active": True}})
    assert row["observation_scope"] == "TERMINAL"
    assert row["lifecycle_status"]["active"] is True  # No invented deactivation reply.
    assert row["sensor_age_ns"]["scan"] == 1_400_000_000
    assert row["sensor_freshness"] == {"required": False,
        "evaluated_monotonic_ns": 2_400_000_000, "fresh": False}
    assert row["diagnostics"][0]["stale"]
    assert row["diagnostics"][0]["observation_scope"] == "TERMINAL"


def test_actual_twenty_hz_stream_distinguishes_receipt_jitter_and_missing_commands():
    telemetry = helper()
    for index in range(41):
        stamp = 1_000_000_000+index*50_000_000
        telemetry.observe_command(command(), stamp, stamp+(10_000_000 if index % 2 else 0))
    row = observation(telemetry, 3_000_000_000)["controller"]
    assert row["source_hz"] == 20.
    assert row["source_max_gap_ns"] == 50_000_000
    assert row["receipt_max_gap_ns"] == 60_000_000
    telemetry.observe_command(command(v=0.), 3_500_000_000, 3_500_000_000)
    row = observation(telemetry, 3_500_000_000)["controller"]
    assert row["source_max_gap_ns"] == 500_000_000 and row["stop_count"] == 1
    row = observation(telemetry, 6_000_000_000)["controller"]
    assert row["source_hz"] is None and row["last_command_age_ns"] == 2_500_000_000


def test_body_clearance_and_coverage_preserve_geometry_measurement_and_stale_state():
    telemetry = helper()
    # Front body edge is x=.26, scanner x=-.005, return x=.36: .10 m clearance.
    scan = NS(ranges=[.365, .28], angle_min=0., angle_increment=math.pi/2,
        range_min=.08, range_max=8.)
    telemetry.observe_scan(scan, 1_000_000_000)
    first = observation(telemetry, 1_000_000_000)
    assert math.isclose(first["wall_clearance"]["front_m"], .1)
    assert first["wall_clearance"]["measurement_monotonic_ns"] == 1_000_000_000
    first_area = first["coverage"]["footprint_raster_area_m2"]
    assert first_area > 0 and first["coverage"]["frame_id"] == GLOBAL_FRAME_ID
    stale = observation(telemetry, 2_000_000_000, tf_ns=1_000_000_000, pose=(2., 2., 0.))
    assert stale["coverage"]["footprint_raster_area_m2"] == first_area
    assert stale["coverage"]["distance_m"] == 0. and not stale["coverage"]["available"]
    duplicate = observation(telemetry, 1_100_000_000, tf_ns=1_000_000_000, pose=(.1, 0., 0.))
    assert duplicate["coverage"]["footprint_raster_area_m2"] == first_area


def test_ros_uint8_diagnostics_and_errors_are_bounded_and_keep_original_time():
    telemetry = helper()
    telemetry.observe_diagnostics(NS(header=NS(stamp=NS(sec=1, nanosec=5)),
        status=[NS(name="controller", level=b"\x02", message="failure", hardware_id="nav2",
            values=[NS(key="detail", value="a"*1000)]*20)]), 1_100_000_000)
    for index in range(20):
        telemetry.record_error(1_100_000_000+index, "NAVIGATION_FAILED", index, "message"*50, index)
    row = observation(telemetry, 1_200_000_000)
    diagnostic = row["diagnostics"][0]
    assert diagnostic["level"] == 2 and diagnostic["measurement_monotonic_ns"] == 1_000_000_005
    assert diagnostic["source_age_ns"] == 199_999_995
    assert len(diagnostic["values"]) == 8 and row["diagnostics_truncated_count"] == 12
    assert row["navigation_error_count"] == 20 and len(row["navigation_errors"]) == 8
    assert len(json.dumps(row)) < 8192


def test_snapshot_reader_reports_stale_and_superseded_without_renewing_source(tmp_path):
    sampler = Nav2ObservationSampler(tmp_path)
    sampler.path.parent.mkdir(parents=True, exist_ok=True)
    def write(sequence, stamp, generation=10):
        temporary = sampler.path.with_suffix(".tmp")
        temporary.write_text(json.dumps({"nav2_observation": {
            "schema": NAV2_OBSERVATION_SCHEMA, "sample_sequence": sequence,
            "worker_generation": generation, "measurement_monotonic_ns": stamp}}))
        temporary.replace(sampler.path)
    write(1, 1_000_000_000)
    first = sampler.sample(1_100_000_000)
    assert first["measurement_monotonic_ns"] == 1_000_000_000
    assert first["observer_received_monotonic_ns"] == 1_100_000_000
    write(4, 1_200_000_000)
    assert sampler.sample(1_300_000_000)["snapshots_superseded"] == 2
    assert sampler.sample(2_300_000_001)["event_type"] == "nav2_observation_unavailable"
    assert sampler.sample(2_400_000_000) is None
    write(5, 2_500_000_000)
    recovered = sampler.sample(2_600_000_000)
    assert recovered["available"] and recovered["recovered_after_unavailable"]
    assert recovered["measurement_monotonic_ns"] == 2_500_000_000
    assert recovered["sample_sequence"] == 5 and recovered["worker_generation"] == 10
    assert sampler.sample(2_700_000_000) is None
    assert sampler.sample(3_600_000_000)["event_type"] == "nav2_observation_unavailable"
    assert sampler.sample(3_700_000_000) is None
    write(1, 3_800_000_000, generation=20)
    restarted = sampler.sample(3_900_000_000)
    assert restarted["available"] and restarted["recovered_after_unavailable"]
    assert restarted["worker_generation"] == 20 and restarted["sample_sequence"] == 1
    assert restarted["snapshots_superseded"] == 0
    assert sampler.sample(4_000_000_000) is None


def test_snapshot_reader_accepts_full_bounded_status_and_rejects_oversize(tmp_path):
    sampler = Nav2ObservationSampler(tmp_path)
    sampler.path.parent.mkdir(parents=True, exist_ok=True)
    row = {"schema": NAV2_OBSERVATION_SCHEMA, "sample_sequence": 1,
        "worker_generation": 10, "measurement_monotonic_ns": 1_000_000_000}
    sampler.path.write_text(json.dumps({"nav2_observation": row, "other": "x"*140_000}))
    assert sampler.sample(1_100_000_000)["available"]
    row["sample_sequence"] = 2
    sampler.path.write_text(json.dumps({"nav2_observation": row, "other": "x"*262_144}))
    rejected = sampler.sample(1_200_000_000)
    assert not rejected["available"] and rejected["reason"] == "NAV2_STATUS_EXCEEDS_BOUND"


def test_five_hz_timing_window_keeps_unsampled_cycle_delay_and_distinct_pipeline_wall():
    from test_flight_recorder import closed_stop_record
    timing = RuntimeTimingAccumulator(20_000_000)
    stamp = 1_000_000_000
    for index in range(10):
        stamp += 60_000_000 if index == 5 else 20_000_000
        timing.observe_tick_start(stamp, stamp-1_000_000)
        timing.observe_control(5_000_000)
        timing.observe_control_phase("PIPELINE_TOTAL", 1_000_000)
    window = timing.take_capture_window()
    assert window.tick_count == 10 and window.period_max_ns == 60_000_000
    assert window.control_wall_max_ns == 5_000_000 and window.pipeline_wall_max_ns == 1_000_000
    record = replace(closed_stop_record(), evidence=(window,))
    encoded = encode_behavior_record(project_behavior_record(record))
    assert encoded["tick_evidence"][0]["period_max_ns"] == 60_000_000
    assert timing.take_capture_window() is None
    assert timing.snapshot().period_max_ns == 60_000_000
    # Consecutive capture windows include the cross-window interval exactly
    # once; deriving frequency from the timestamp span must agree with sums.
    next_start = stamp
    for _ in range(10):
        stamp += 20_000_000
        timing.observe_tick_start(stamp, stamp)
        timing.observe_control(2_000_000)
    following = timing.take_capture_window()
    assert following.window_start_monotonic_ns == next_start
    assert following.window_end_monotonic_ns-following.window_start_monotonic_ns == following.period_sum_ns
    assert following.period_count*1e9/following.period_sum_ns == 50.


def test_nav2_producer_snapshot_reaches_real_mcap_without_control_payload(tmp_path):
    from test_flight_recorder import closed_stop_record
    session = ProcessMcapCaptureSession("nav2-diag", tmp_path/"nav2.mcap", configuration={},
        project_root=tmp_path, config=McapCaptureConfig(mode="append_only", tick_sample_hz=5))
    session.start()
    try:
        stamp = time.monotonic_ns()
        producer = helper()
        producer.observe_action_result(stamp-1, NS(status=6,
            result=NS(error_code=208, error_msg="No valid path")),
            request=dict(mission_id="return-mission", goal_id="origin", mode="NAVIGATE"),
            action_kind="NAVIGATE", action_generation=1, child_goal_id=21,
            cancel_requested=False)
        telemetry = observation(producer, stamp)
        path = Nav2ObservationSampler(tmp_path).path
        path.write_text(json.dumps({"nav2_observation": telemetry}))
        session.observe(closed_stop_record())
        time.sleep(.08)  # One metadata poll, independent of control queue delivery.
    finally:
        result = session.finalize(NS(status=0))
    reader = McapReader(result)
    assert reader.capture_integrity()["integrity"]["complete"]
    rows = [row for _, row in reader.iter_json_messages(topics=[EVENT_TOPIC])
        if row.get("source_topic") == NAV2_OBSERVATION_TOPIC]
    assert len(rows) == 1 and rows[0]["payload"]["measurement_monotonic_ns"] == stamp
    outcome = rows[0]["payload"]["action_results"][0]
    assert (outcome["mission_id"], outcome["child_goal_id"], outcome["status"], outcome["code"]) == (
        "return-mission", 21, 6, 208)
    ticks = [row for _, row in reader.iter_json_messages(topics=[TICK_TOPIC])]
    assert len(ticks) == 1 and NAV2_OBSERVATION_SCHEMA not in json.dumps(ticks)
