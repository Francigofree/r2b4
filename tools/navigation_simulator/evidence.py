"""MCAP entry points reuse native integrity, direct MCAP, DIAG and Replayer."""
from __future__ import annotations

from collections import Counter, deque
import hashlib
import json
import math
from pathlib import Path
import subprocess

from .scenario import SCHEMA, builtin, validate


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def file_hash(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            result.update(block)
    return result.hexdigest()


def write(path, value):
    Path(path).write_text(json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n")


def source_snapshot(root):
    """Follow the canonical runtime import closure, including working-tree edits."""
    from v3.replay import _source_first_paths
    root = Path(root)
    paths = set(_source_first_paths(root))
    paths.update(str(path.relative_to(root)) for path in (root / "tools/navigation_simulator").glob("*.py"))
    paths.update(str(path.relative_to(root)) for path in (root / "r2b4_perception").glob("*.py"))
    paths.update(("r2b4_orchestration/vision_client.py", "r2b4_orchestration/vision_contracts.py",
                  "r2b4_orchestration/process_affinity.py", "r2b4_perception/vision_media_socket.py"))
    paths.update(str(path.relative_to(root)) for path in (root / "tools/navigation_simulator").glob("*.c"))
    for folder,pattern in (('src','*.c'),('include','*.h'),('vendor/cobs','*.[ch]')):
        paths.update(str(path.relative_to(root)) for path in (root/'firmware/pico_drive'/folder).glob(pattern))
    paths.update(("tools/nav2_navigation_probe.py", "tools/nav2_planner.py", "tools/following_server.py", "tools/slam_toolbox.py",
                  "r2b4_navigation/navigation_bridge.py", "r2b4_navigation/planner_bridge.py",
                  "r2b4_navigation/service_readiness.py",
                  "r2b4_hardware/slam_toolbox_bridge.py",
                  "r2b4_navigation/room_cruise.py", "r2b4_navigation/recovery.py",
                  "r2b4_navigation/frontier.py",
                  "v3/adapters/robot_localization.py", "v3/robot_localization_bridge.py",
                  "conf/robot_localization.yaml",
                  "r2b4_orchestration/motion_simulation.py", "tools/tuners/r2b4_navigation_autotuner.py",
                  "tools/tuners/r2b4_motion_tuner.py", "conf/nav2_planner.yaml", "conf/slam_toolbox.yaml",
                  "conf/nav2_navigate.xml", "deploy/build_nav2_following.sh",
                  "deploy/following-requirements.txt",
                  "deploy/nav2-following-completed-pose.patch",
                  "conf/frontier_exploration.yaml", "conf/nav2_fastdds.xml", "conf/ros_fastdds.xml"))
    paths.update(str(path.relative_to(root)) for path in (root / "robot_skills").glob("*.py"))
    paths.update(("r2b4_orchestration/system_validation.py", "r2b4_orchestration/measurements.py",
                  "robot_skills/room_cruise.py", "r2b4_orchestration/robot_sdk.py",
                  "r2b4_orchestration/robot_runtime.py", "r2b4_orchestration/robot_protocol.py",
                  "r2b4_orchestration/skill_runtime.py", "r2b4_orchestration/skill_worker.py",
                  "r2b4_orchestration/skill_library.py", "r2b4_orchestration/behavior_system.py",
                  "r2b4_orchestration/skill_observation.py",
                  "r2b4_orchestration/person_identity.py", "r2b4_orchestration/person_client.py",
                  "tools/ros_service_demand.py", "v3/operator_controller.py",
                  "v3/robot_interface.py", "v3/interface_adapters.py", "v3/adapters/motion_interface.py",
                  "r2b4_orchestration/subsystems.py"))
    # ROS algorithms and the wheel-aware adapter include compiled production
    # code; a rebuilt binary must invalidate comparison evidence as well.
    for relative in ("runtime/deps/nav2-wheel-adapter/lib/libr2b4_nav2_wheel_adapter.so",
                     "runtime/deps/nav2-planner/lib/libnav2_smac_planner.so",
                     "runtime/deps/nav2-planner/lib/libmppi_controller.so",
                     "runtime/deps/nav2-planner/lib/libnav2_rotation_shim_controller.so",
                     "runtime/deps/nav2-planner/lib/libnav2_regulated_pure_pursuit_controller.so",
                     "runtime/deps/nav2-following/lib/opennav_following/opennav_following",
                     "runtime/deps/nav2-following/lib/libopennav_following_core.so",
                     "runtime/deps/nav2-following/lib/libcontroller.so",
                     "runtime/deps/nav2-following/lib/libpose_filter.so",
                     "runtime/deps/nav2-following/lib/libsmooth_control_law.so",
                     "runtime/deps/nav2-following/upstream_revision",
                     "runtime/deps/nav2-following/adaptation.sha256",
                     "runtime/deps/nav2-planner/lib/libmppi_critics.so",
                     "runtime/deps/slam-toolbox/lib/libasync_slam_toolbox.so",
                     "runtime/deps/slam-toolbox/lib/liblocalization_slam_toolbox.so",
                     "runtime/deps/nav2-planner/lib/nav2_controller/controller_server",
                     "runtime/deps/nav2-planner/lib/nav2_planner/planner_server",
                     "runtime/deps/nav2-planner/lib/robot_localization/ekf_node",
                     "runtime/deps/slam-toolbox/lib/slam_toolbox/async_slam_toolbox_node",
                     "runtime/deps/slam-toolbox/lib/slam_toolbox/localization_slam_toolbox_node",
                     "runtime/deps/frontier-exploration/lib/explore_lite/explore"):
        if (root/relative).is_file():
            paths.add(relative)
    files = {path: file_hash(root / path) for path in sorted(paths) if (root / path).is_file()}
    def git(*args):
        result = subprocess.run(["git", *args], cwd=root, capture_output=True, text=True, timeout=5)
        return result.stdout.strip() if result.returncode == 0 else None
    return {"sha256": digest(files), "files": files, "git_head": git("rev-parse", "HEAD"),
            "git_status": git("status", "--short"), "scope": "current runtime import closure, simulator and navigation configs"}


def replay(capture, root, output):
    from v3.replay import replay_capture, V3ReplayError, write_replay_result
    from v3.mcap_replay_bridge import McapReplayBridgeError, ReplayWindow
    from v3.mcap_reader import McapReader, McapReadError
    if Path(capture).suffix == ".mcap":
        try:
            final_metadata = McapReader(capture).latest_metadata("r2b4.capture.final")
            count = int(final_metadata.get("tick_count", 0))
            sampled_core = final_metadata.get("sample_replay_complete") == "true"
        except (McapReadError, ValueError):
            count = 0  # The canonical reader below owns the actual rejection.
            sampled_core = False
        if count > ReplayWindow().max_materialized_ticks and not sampled_core:
            result = _replay_windows(capture, root, output)
            write_replay_result(result, output)
            return result
    try:
        result = replay_capture(capture, project_root=root)
    except (V3ReplayError,McapReplayBridgeError) as exc:
        if "bounded materialization budget" in str(exc) and Path(capture).suffix == ".mcap":
            result = _replay_windows(capture, root, output)
        else:
            result = {"status": "BLOCKED", "reason": str(exc), "physical_output": False}
        write_replay_result(result, output)
    else:
        write_replay_result(result, output)
    return result


def _replay_windows(capture, root, output, *, window_ticks=1000):
    """Use canonical checkpoint slices without raising the native memory bound."""
    from v3.mcap_reader import TICK_TOPIC
    from v3.mcap_replay_bridge import McapReplayBridgeError, ReplayBatch, ReplayWindow
    from v3.replay import V3ReplayError, write_replay_result, _payload_sha256
    windows = []
    if type(window_ticks) is not int or not 1 <= window_ticks <= 1000:
        raise ValueError("window_ticks must be within [1, 1000]")
    authority_sha256 = None
    total = 0
    ranges = []
    reason = None
    try:
        with ReplayBatch(capture, project_root=root) as batch:
            authority_sha256 = batch.authority_sha256
            start = end = previous = None
            count = size = 0
            for message in batch.reader.iter_messages(topics=(TICK_TOPIC,)):
                if previous is not None and message.sequence != previous + 1:
                    raise McapReplayBridgeError("REPLAY_TICK_SEQUENCE_GAP")
                previous = message.sequence
                if count and (count >= window_ticks or size + len(message.data) > 32*1024*1024):
                    ranges.append((start, end, count))
                    start, count, size = None, 0, 0
                start = message.sequence if start is None else start
                end = message.sequence
                count, size = count + 1, size + len(message.data)
            if count:
                ranges.append((start, end, count))
            if sum(row[2] for row in ranges) != batch.final_event["captured_tick_count"]:
                raise McapReplayBridgeError("REPLAY_SOURCE_TICK_COUNT_MISMATCH")
            for start, end, count in ranges:
                path = Path(output).with_name(f"{Path(output).stem}_ticks_{start}_{end}.json")
                result = batch.run(ReplayWindow(requested_start_tick_id=start, requested_end_tick_id=end))
                if result["status"] == "MATCH":
                    scope = result.get("scope", {}).get("resolved", {})
                    if (result.get("capture", {}).get("sha256") != authority_sha256
                            or scope.get("first_tick_id") != start or scope.get("last_tick_id") != end
                            or scope.get("tick_count") != count
                            or result.get("determinism", {}).get("selected_tick_count") != count):
                        raise McapReplayBridgeError("REPLAY_WINDOW_COVERAGE_OR_SOURCE_MISMATCH")
                write_replay_result(result, path)
                windows.append(dict(start_tick_id=start, end_tick_id=end, tick_count=count,
                    status=result["status"], result=path.name, result_sha256=result.get("result_sha256"),
                    reason=result.get("reason")))
                total += count
                if result["status"] != "MATCH":
                    break
    except (V3ReplayError, McapReplayBridgeError) as exc:
        reason = str(exc)
    aggregate = dict(schema="R2B4_NATIVE_REPLAY_WINDOWS_V1", physical_output=False,
        status="BLOCKED" if reason else "MATCH" if windows and len(windows)==len(ranges)
            and all(w["status"]=="MATCH" for w in windows) else windows[-1]["status"] if windows else "BLOCKED",
        reason=reason,
        scope="all decision ticks, independent canonical checkpoint slices",
        continuous_state_comparison=False,
        capture=str(Path(capture).resolve()), source_sha256=authority_sha256,
        source_scope=dict(first_tick_id=ranges[0][0] if ranges else None,
                          last_tick_id=ranges[-1][1] if ranges else None,
                          tick_count=sum(row[2] for row in ranges)),
        selected_tick_count=total, windows=windows)
    aggregate["result_sha256"] = _payload_sha256(aggregate)
    return aggregate


def analyze(capture, root, output, *, compile_reports=True):
    from v3.mcap_inspect import inspect_mcap
    from v3.mcap_reader import McapReader, TICK_TOPIC, EVENT_TOPIC
    capture, output = Path(capture), Path(output)
    inspection = inspect_mcap(capture, deep=True)
    result = {"schema": "R2B4_LOCAL_NAVIGATION_ANALYSIS_V1", "source": str(capture.resolve()),
              "source_sha256": file_hash(capture), "inspection": inspection, "physical_output": False,
              "findings": [], "reports": {}, "analysis_source_sha256":source_snapshot(root)["sha256"]}
    if inspection["status"] != "PASS" or inspection["final_metadata"].get("complete")!="true":
        result.update(status="BLOCKED", reason="CAPTURE_INTEGRITY_FAILURE")
        write(output / "analysis.json", result)
        return result
    reader = McapReader(capture)
    counts = Counter()
    prior = None
    first = last = None
    path_length = 0.
    sample_count = 0
    findings = result["findings"]
    # Stream compact scalar timeline; full payloads remain in MCAP.
    with (output / "timeline.ndjson").open("w") as timeline:
        for message, row in reader.iter_json_messages(topics=(TICK_TOPIC, EVENT_TOPIC)):
            if message.topic == EVENT_TOPIC:
                if row.get("source_topic") != "v3.navigation_decision":
                    continue
                row = row.get("payload", {})
            layers = row.get("expected", {}).get("layers", {})
            if not layers:
                continue
            timestamp = row.get("monotonic_ns", message.log_time_ns)
            tick = row.get("tick_id", message.sequence)
            nav, mission, final = (layers.get(key, {}) for key in ("L6", "L5", "L12"))
            estimate = layers.get("L3", {})
            pose = estimate.get("global_pose") or estimate.get("local_pose")
            item = {"tick_id": tick, "measurement_monotonic_ns": timestamp, "topic": message.topic,
                    "mission_id": mission.get("mission_id"), "mode": mission.get("mode"),
                    "navigation_status": nav.get("status"), "navigation_reason": nav.get("reason"),
                    "goal": nav.get("local_goal"), "safety": final.get("safety_decision"),
                    "safety_reason": final.get("reason"), "fault_layer": row.get("expected", {}).get("fault_layer"),
                    "pose": pose}
            timeline.write(json.dumps(item, allow_nan=False) + "\n")
            counts[str(nav.get("reason"))] += 1
            if message.topic != TICK_TOPIC:
                continue
            sample_count += 1
            first = timestamp if first is None else first
            last = timestamp
            if pose and prior and timestamp > prior[0]:
                old = prior[1]
                if pose.get("frame_id") == old.get("frame_id"):
                    path_length += math.hypot(pose["x_m"]-old["x_m"], pose["y_m"]-old["y_m"])
            if pose:
                prior = timestamp, pose
            if len(findings) < 64 and (item["fault_layer"] or final.get("safety_decision") == "FAULT"):
                findings.append({"kind": "RECORDED_FAULT", "tick_id": tick, "monotonic_ns": timestamp,
                                 "layer": item["fault_layer"] or "L12", "value": final.get("reason"), "causal_proof": False})
    span = (last-first)/1e9 if first is not None and last is not None else 0.
    result.update(status="PASS", timeline=str(output / "timeline.ndjson"),
                  measurements={"sample_count": sample_count, "duration_s": span,
                                "sample_rate_hz": (sample_count-1)/span if span else None,
                                "sampled_estimated_path_length_m": path_length,
                                "navigation_reasons": dict(counts)},
                  replay_eligible=inspection["final_metadata"].get("replay_complete") == "true",
                  limitations=["Sampled estimates are not physical ground truth or a counterfactual sensor stream.",
                               "Findings identify recorded boundaries; upstream cause requires causal evidence."])
    if compile_reports:
        from tools.diag.context import open_context
        from tools.diag.registry import build_default_registry
        context = open_context(Path(root), capture)
        result["mcap"] = context.bundle.inspect()
        registry = build_default_registry()
        with context.bundle.read_session():
            reports = {name: registry.run(name, context).as_dict()
                for name in ("navigation", "navigation_root_cause", "motion_performance")}
        # Publish only after the shared snapshot's closing hash succeeded.
        for name, report in reports.items():
            write(output / (name + ".json"), report)
            result["reports"][name] = str(output / (name + ".json"))
        if context.facts.scan_status != "COMPLETE":
            result.update(status="BLOCKED", reason="MCAP_SCAN_INCOMPLETE")
    write(output / "analysis.json", result)
    return result


def scenario_from_mcap(capture):
    """Reconstruct occupied cells only from scan-bound passive map observations.

    This yields a labelled approximate experiment, never invented replay input.
    A missing observation/pose association is an explicit blocker.
    """
    from v3.mcap_inspect import inspect_mcap
    from v3.mcap_reader import McapReader, TICK_TOPIC, EVENT_TOPIC, RUNTIME_TOPIC
    from v3.navigation_map_capture import validate_navigation_map
    capture = Path(capture)
    inspection = inspect_mcap(capture, deep=True)
    if inspection["status"] != "PASS":
        raise ValueError("MCAP integrity failed")
    reader = McapReader(capture)
    runtime = reader.first_json(RUNTIME_TOPIC)
    metadata = runtime[1].get("metadata", {}) if runtime else {}
    if metadata.get("source") == "simulation" and isinstance(metadata.get("scenario"), dict):
        original = metadata["scenario"]
        if original.get("schema") == SCHEMA:
            return validate(original)
    poses = deque(maxlen=8)
    observations = []
    incident=None
    for message,row in reader.iter_json_messages(topics=(TICK_TOPIC,EVENT_TOPIC)):
        if message.topic==EVENT_TOPIC:
            if row.get("source_topic")!="v3.navigation_decision":
                continue
            row=row.get("payload",{})
        layers=row.get("expected",{}).get("layers",{})
        fault=row.get("expected",{}).get("fault_layer")
        if fault or layers.get("L12",{}).get("safety_decision")=="FAULT" or layers.get("L6",{}).get("status")=="FAILED":
            incident={"tick_id":row.get("tick_id"),"monotonic_ns":row.get("monotonic_ns",message.log_time_ns),
                      "fault_layer":fault,"navigation_reason":layers.get("L6",{}).get("reason"),
                      "safety_reason":layers.get("L12",{}).get("reason")}
            break
    # First scan-bound scene only; avoids combining moving objects and drift
    # over an entire run into one purported static world.
    window=({"start_ns":max(0,incident["monotonic_ns"]-500_000_000),
             "end_ns":incident["monotonic_ns"]+250_000_000} if incident else {})
    for message, row in reader.iter_json_messages(topics=(TICK_TOPIC, EVENT_TOPIC),**window):
        if message.topic == TICK_TOPIC:
            pose = row.get("expected", {}).get("layers", {}).get("L3", {}).get("global_pose")
            if pose:
                poses.append((row.get("monotonic_ns", message.log_time_ns), pose))
        elif row.get("source_topic") == "v3.navigation_map":
            observation = validate_navigation_map(row.get("payload"))
            measured = observation["measurement_monotonic_ns"]
            prior = [(abs(t-measured), t, pose) for t, pose in poses if t <= measured and measured-t <= 250_000_000]
            if prior and observation["sensor_health"] == "OK":
                _, timestamp, pose = min(prior, key=lambda item: item[0])
                observations.append((observation, timestamp, pose))
                break
    if not observations:
        raise ValueError("SCENARIO_BLOCKED: no healthy navigation_map with a preceding global pose within 250 ms; supply an explicit world")
    observation, timestamp, pose = observations[0]
    cells = sorted({(math.floor(x/.2), math.floor(y/.2)) for x,y in observation["points_xy_m"]
                    if math.hypot(x,y) > .4})
    if not cells:
        raise ValueError("SCENARIO_BLOCKED: no usable occupied endpoints")
    scene = builtin("room")
    scene.update(environment_id="mcap_approximation", behavior="roomcruise",
                 expect={"goal_reached": False, "minimum_path_m": .0, "maximum_stationary_s": 15.},
                 walls=[[x*.2,y*.2,(x+1)*.2,(y+1)*.2] for x,y in cells[:64]],
                 room={"x_min_m": min(-2., min(x*.2 for x,y in cells)-.5),
                       "x_max_m": max(2., max((x+1)*.2 for x,y in cells)+.5),
                       "y_min_m": min(-2., min(y*.2 for x,y in cells)-.5),
                       "y_max_m": max(2., max((y+1)*.2 for x,y in cells)+.5)},
                 provenance={"capture": str(capture.resolve()), "capture_sha256": file_hash(capture),
                             "scan_sequence": observation["source_sequence"],
                             "measurement_monotonic_ns": observation["measurement_monotonic_ns"],
                             "pose_monotonic_ns": timestamp, "pose": pose,
                             "recorded_incident":incident,
                             "reconstruction": "single robot-base endpoint cloud, 0.2 m occupied cells, approximate room bounds",
                             "truncated_cells": max(0,len(cells)-64), "exact_replay": False,
                             "unobserved_space": "assumed empty; requires human review", "causal_reproduction_proven": False})
    return validate(scene)
