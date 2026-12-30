"""Host lifecycle for isolated Nav2 compute; V3 retains all motor authority."""
from __future__ import annotations

import argparse
from tools import ros_service_demand as demand
from contextlib import contextmanager
import fcntl
from functools import partial
import math
import json
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import time

from tools.slam_toolbox import (_read_json, _write_json, _process_start, _ros_environment,
                               _terminate_with_parent, _apply_ros_affinity)
from r2b4_navigation.lifecycle import Nav2LifecycleMonitor
from r2b4_navigation.service_readiness import probe_service
from v3.live_io_paths import runtime_mailbox_path


_RECOVERY_STABLE_S = 60.0
# One outer contract for cold Python/ROS bootstrap plus the monitor's own
# convergence window. Neither readiness freshness nor a motion lease uses it.
_COLD_BOOTSTRAP_TIMEOUT_S = 30.0
_STARTUP_MARGIN_S = 5.0
_STARTUP_TIMEOUT_S = (_COLD_BOOTSTRAP_TIMEOUT_S
                      + Nav2LifecycleMonitor.STARTUP_TIMEOUT_NS/1_000_000_000
                      + _STARTUP_MARGIN_S)

def _socket_identity(path):
    try:
        value = path.stat()
        return [value.st_dev, value.st_ino] if stat.S_ISSOCK(value.st_mode) else None
    except FileNotFoundError:
        return None


def _children_alive(state):
    return any(started is not None and _process_start(int(pid)) == started
               for pid, started in state.get("child_process_starts", {}).items())


def _child_process_status(state, root):
    """Observe recorded child identities; the launch PID list is historical."""
    starts = state.get("child_process_starts", {})
    children = dict.fromkeys([str(pid) for pid in state.get("children", [])] + list(starts))
    result = {}
    for key in children:
        pid = int(key)
        current, recorded = _process_start(pid), starts.get(key)
        if state.get("root") != str(root) or recorded is None:
            identity = "UNVERIFIED"
        elif current is None:
            identity = "EXITED"
        else:
            identity = "MATCH" if current == recorded else "PID_REUSED"
        result[key] = {"pid": pid, "identity": identity, "running": identity == "MATCH",
                       "observed_process_start": current}
    return result


def _remove_owned_socket(paths, state, root):
    """Recover only the exact endpoint recorded by a now-dead own session."""
    children = state.get("child_process_starts", {})
    identity = state.get("socket_identity")
    if (state.get("root") != str(root) or _process_start(state.get("pid")) is not None
            or not identity or not children or any(value is None for value in children.values())
            or _children_alive(state)
            or _socket_identity(paths["socket"]) != identity):
        return False
    paths["socket"].unlink(missing_ok=True)
    return True


def _paths(root, service="navigation"):
    if service not in {"navigation", "following"}:
        raise ValueError("unsupported navigation service")
    work = root / "runtime" / ("following_server" if service == "following" else "nav2_planner")
    full = _read_json(root / "conf" / "vezerles.json").get("runtime", {}).get("nav2_navigation") is not None
    status_path = runtime_mailbox_path(None, root, filename=(
        "following_status.json" if service == "following" else "nav2_status.json"))
    return {"work": work, "state": work / "supervisor.json", "status": status_path,
            "socket": root / "runtime" / ("following_server.sock" if service == "following" else "nav2_navigation.sock" if full else "nav2_planner.sock"),
            "prefix": root / "runtime" / "deps" / "nav2-planner",
            "overlay": root / "runtime" / "deps" / "nav2-wheel-adapter",
            "following": root / "runtime" / "deps" / "nav2-following",
            "frontier": root / "runtime" / "deps" / "frontier-exploration",
            "frontier_params": root / "conf" / "frontier_exploration.yaml",
            "params": root / "conf" / "nav2_planner.yaml", "geometry": work / "geometry.yaml",
            "bt": root / "conf" / "nav2_navigate.xml"}


def _resolved_config(root):
    from r2b4_orchestration.config import ConfigResolver
    conf = root / "conf"
    return ConfigResolver(conf/"hardver.json", conf/"fizika.json", conf/"speed_map.json",
                          conf/"vezerles.json").resolve()


def _resolved_control(root):
    return _resolved_config(root).runtime.composition.live_control.control


def _navigation_environment(paths, root):
    env = _ros_environment(root, paths["prefix"])
    # Bound FastDDS service/action response discovery waits in this edge only.
    # RMW 8.4.4 loads the service profile without enabling XML overrides for its
    # history-memory policy, so retain the normal RMW allocation defaults.
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(root / "conf" / "nav2_fastdds.xml")
    env["AMENT_PREFIX_PATH"] = str(paths["overlay"]) + os.pathsep + env.get("AMENT_PREFIX_PATH", "")
    env["LD_LIBRARY_PATH"] = str(paths["overlay"] / "lib") + os.pathsep + env.get("LD_LIBRARY_PATH", "")
    frontier = paths["frontier"]
    env["AMENT_PREFIX_PATH"] = str(frontier) + os.pathsep + env["AMENT_PREFIX_PATH"]
    env["LD_LIBRARY_PATH"] = str(frontier / "lib") + os.pathsep + env["LD_LIBRARY_PATH"]
    env["PYTHONPATH"] = str(frontier / "lib/python3.12/site-packages") + os.pathsep + env.get("PYTHONPATH", "")
    following = paths["following"]
    env["AMENT_PREFIX_PATH"] = str(following) + os.pathsep + env["AMENT_PREFIX_PATH"]
    env["LD_LIBRARY_PATH"] = str(following / "lib") + os.pathsep + env["LD_LIBRARY_PATH"]
    return env


def _write_geometry(paths, control):
    import json
    navigation = control.navigation
    rear = navigation.footprint_center_x_m - navigation.footprint_length_m/2
    front = navigation.footprint_center_x_m + navigation.footprint_length_m/2
    half_width = navigation.footprint_width_m/2
    padding = max(navigation.footprint_safety_margin_m,
                  control.lidar_safety.minimum_clearance_m)
    from r2b4_navigation.footprint import padded_footprint
    footprint = padded_footprint((rear, front, -half_width, half_width), padding)
    radius = max(math.hypot(x, y) for x, y in footprint)
    text = ""
    for name in ("global_costmap", "local_costmap"):
        text += (f"{name}:\n  {name}:\n    ros__parameters:\n"
                 f"      footprint: {json.dumps(json.dumps(footprint))}\n"
                 "      footprint_padding: 0.0\n")
    limits = control.operational_constraints
    constraints = control.mission.default_constraints
    # Native RPP receives the resolved translation ceiling and rotation ramp.
    # V3 L9 still owns physical acceleration and the final mission envelope.
    text += ("controller_server:\n  ros__parameters:\n    goal_checker:\n"
             f"      xy_goal_tolerance: {constraints.goal_tolerance_m / 2}\n"
             f"      yaw_goal_tolerance: {constraints.yaw_tolerance_rad / 2}\n"
             "    FollowPath:\n"
             f"      desired_linear_vel: {limits.max_v_mps}\n"
             f"      max_angular_accel: {limits.max_angular_acceleration_rad_s2}\n")
    # Recovery proposals cross the same physical wheel and L9/L12 boundaries.
    text += ("behavior_server:\n  ros__parameters:\n"
             "    min_rotational_vel: 0.0\n"
             f"    max_rotational_vel: {min(1.2, limits.max_omega_rad_s)}\n"
             f"    rotational_acc_lim: {limits.max_angular_acceleration_rad_s2}\n")
    # Load the maintained tree during lifecycle activation, before admission.
    text += ("bt_navigator:\n  ros__parameters:\n"
             f"    default_nav_to_pose_bt_xml: {json.dumps(str(paths['bt']))}\n")
    text += ("following_server:\n  ros__parameters:\n"
             f"    detection_timeout: {control.world_model.person_track_reacquire_max_age_ns / 1e9}\n"
             f"    desired_distance: {navigation.follow_person_stand_off_m}\n"
             f"    linear_tolerance: {navigation.follow_person_distance_deadband_m}\n"
             f"    controller.v_linear_max: {limits.max_v_mps}\n"
             f"    controller.v_angular_max: {limits.max_omega_rad_s}\n"
             f"    controller.rotate_to_heading_max_angular_accel: {limits.max_angular_acceleration_rad_s2}\n")
    paths["geometry"].write_text(text)
    return radius


def _person_config(resolved):
    """One resolved configuration for the independent Following consumer."""
    control = resolved.runtime.composition.live_control.control
    world, nav = control.world_model, control.navigation
    keys = ("person_lidar_angular_margin_rad", "person_lidar_cluster_depth_m", "person_lidar_min_points",
        "person_track_prediction_max_age_ns",
        "person_track_max_speed_mps", "person_track_reacquire_max_age_ns", "scan_history_max_age_ns",
        "person_lidar_max_skew_ns", "person_track_radius_m", "person_track_max_association_distance_m",
        "person_track_max_age_ns")
    from r2b4_navigation.transport import SENSOR_MAX_AGE_NS
    source = resolved.runtime.sensor_inputs.inputs.person_detection_source
    detector = resolved.runtime.sensor_inputs.person_detection_backend
    if source is None:
        raise ValueError("Following requires a configured person detector")
    return {**{key: getattr(world, key) for key in keys},
        "maximum_result_age_ns": source.maximum_result_age_ns,
        "maximum_scan_age_ns": SENSOR_MAX_AGE_NS,
        "scan_height_m": resolved.lidar.matcher.lidar_z_offset_m,
        "object_high_confidence": detector.score_threshold,
        "object_low_confidence": detector.tracking_score_threshold,
        "acquisition_min_confidence": nav.follow_person_min_confidence,
        "retention_min_confidence": (nav.follow_person_retention_min_confidence
            if nav.follow_person_retention_min_confidence is not None else nav.follow_person_min_confidence),
        "minimum_safe_distance_m": nav.follow_person_min_safe_distance_m,
        "face_min_confidence": nav.face_person_min_confidence,
        "face_align_tolerance_rad": nav.face_person_align_tolerance_rad,
        "face_release_tolerance_rad": nav.face_person_release_tolerance_rad,
        "face_heading_gain": control.motion_realization.heading_gain,
        "face_minimum_spin_rad_s": control.motion_realization.wheel_limits.minimum_center_spin_rad_s}


def _commands(paths, *, full, radius, robot_geometry=None, controller_limits=None, service="navigation", person_config=None):
    following_only = service == "following"
    if service not in {"navigation", "following"} or following_only and not full:
        raise ValueError("unsupported navigation service mode")
    servers = () if following_only else (("nav2_planner", "planner_server"),)
    if full and not following_only:
        servers += (("nav2_controller", "controller_server"),
                    ("nav2_behaviors", "behavior_server"), ("nav2_bt_navigator", "bt_navigator"))
    commands = []
    # stderr is a file in the supervisor. Native ROS logging runs on the
    # controller/action threads and can block them on filesystem writeback.
    # Keep /rosout (already consumed by Nav2Diagnostics) as the log egress;
    # neither console redirection nor spdlog may write in those threads.
    log_args = ["--disable-stdout-logs", "--disable-external-lib-logs"] if full else []
    for package, executable in servers:
        command = [str(paths["prefix"] / "lib" / package / executable), "--ros-args",
                   *log_args,
                   "--params-file", str(paths["params"]), "--params-file", str(paths["geometry"])]
        if executable in ("controller_server", "behavior_server"):
            command += ["-r", "cmd_vel:=/r2b4/nav2/cmd_vel"]
        commands.append((executable, command))
    if following_only:
        commands.append(("following_server", [str(paths["following"] / "lib/opennav_following/opennav_following"),
            "--ros-args", *log_args, "--params-file", str(paths["params"]),
            "--params-file", str(paths["geometry"]), "-r", "cmd_vel:=/r2b4/nav2/follow_cmd_vel",
            "-r", "velocity_proposal:=/r2b4/nav2/follow_proposal"]))
    # The manager is the sole ROS lifecycle owner. Process supervision remains
    # here; disable manager respawn so two independent recovery loops cannot
    # reconfigure the same servers.
    managed = [executable for _, executable in servers]
    if following_only:
        managed.append("following_server")
    commands.append(("lifecycle_manager", [str(paths["prefix"] / "lib" /
        "nav2_lifecycle_manager" / "lifecycle_manager"), "--ros-args",
        *log_args,
        "-r", "__node:=lifecycle_manager_" + service,
        "-p", "autostart:=true", "-p", "node_names:=[" + ",".join(managed) + "]",
        "-p", "bond_timeout:=2.0", "-p", "attempt_respawn_reconnection:=false",
        "-p", "diagnostic_updater.period:=0.2"]))
    command = [str(paths["prefix"] / "bin" / "python"), "-m",
               "r2b4_navigation.navigation_bridge" if full else "r2b4_navigation.planner_bridge",
               "--socket", str(paths["socket"]), "--status-path", str(paths["status"])]
    if full:
        if robot_geometry is None:
            raise ValueError("Nav2 diagnostics requires resolved robot geometry")
        if controller_limits is None:
            raise ValueError("Nav2 requires resolved controller velocity limits")
        command += ["--service", service, "--behavior-tree", str(paths["bt"]),
                    "--frontier-executable", str(paths["frontier"] / "lib/explore_lite/explore"),
                    "--frontier-params", str(paths["frontier_params"]),
                    "--robot-geometry", json.dumps(robot_geometry, allow_nan=False, separators=(",", ":")),
                    "--controller-limits", json.dumps(controller_limits, allow_nan=False)]
    if following_only:
        if person_config is None:
            raise ValueError("Following requires resolved person configuration")
        command += ["--person-config", json.dumps(person_config, allow_nan=False, separators=(",", ":")),
                    "--vision-owner-python", sys.executable]
    return commands + [("bridge", command)]


def _owned(state, root):
    pid = state.get("pid")
    if type(pid) is not int or pid <= 1 or state.get("root") != str(root) or _process_start(pid) != state.get("process_start"):
        return False
    try:
        args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
        return b"tools.nav2_planner" in args and b"__supervise" in args and os.getpgid(pid) == pid
    except OSError:
        return False


@contextmanager
def _lock(paths):
    paths["work"].mkdir(parents=True, exist_ok=True, mode=0o700)
    with (paths["work"] / "command.lock").open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        yield


def status(root, *, service="navigation", include_observation=True):
    paths = _paths(root, service)
    state = _read_json(paths["state"])
    running = _owned(state, root)
    result = {**state, "running": running, "motor_authority": False,
              "state": state.get("state", "STOPPED"),
              "bridge": _read_json(paths["status"]) if include_observation else {}}
    if not running and result["state"] in ("RUNNING", "STARTING", "RESTARTING"):
        result["state"] = "PROCESS_LOST"
    now = time.monotonic_ns()
    children = _child_process_status(state, root)
    result["child_process_status"] = children
    result["running_children"] = [entry["pid"] for entry in children.values() if entry["running"]]
    bridge, expected = result["bridge"], state.get("bridge_pid")
    identity_verified = (type(expected) is int and bridge.get("pid") == expected
                         and children.get(str(expected), {}).get("running") is True)
    live = (running and identity_verified and result["state"] in ("STARTING", "RUNNING")
            and bridge.get("state") in ("STARTING", "RUNNING"))
    observed = bridge.get("observed_monotonic_ns")
    age = now-observed if type(observed) is int and 0 < observed <= now else None
    checked = bridge.get("lifecycle_status", {}).get("last_response_checked_ns")
    query_age = now-checked if type(checked) is int and 0 < checked <= now else None
    result["bridge_snapshot_status"] = {
        "checked_monotonic_ns": now,
        "kind": "LIVE" if live else "HISTORICAL" if bridge else "MISSING",
        "identity_verified": identity_verified, "age_ns": age,
        "fresh": live and age is not None and age < Nav2LifecycleMonitor.FRESHNESS_NS,
        "lifecycle_response_age_ns": query_age,
        "lifecycle_response_fresh": (live and query_age is not None
                                     and query_age < Nav2LifecycleMonitor.FRESHNESS_NS)}
    owner_live = (running and result["state"] in ("STARTING", "RUNNING")
        and children.get(str(expected), {}).get("running") is True)
    probe = (probe_service(paths["socket"], pid=expected, service=service) if owner_live
        else dict(ready=False, reason="READINESS_OWNER_UNAVAILABLE", checked_monotonic_ns=now))
    result["readiness_probe"] = probe
    result["ready"] = owner_live and result["state"] == "RUNNING" and probe["ready"]
    return result


def _wait_ready(root, pid, child=None, *, service="navigation"):
    deadline = time.monotonic()+_STARTUP_TIMEOUT_S
    current = {}
    while time.monotonic() < deadline:
        # Passive diagnostics may be missing, stale or blocked on disk. Only
        # the live owner and its current ROS lifecycle can satisfy startup.
        current = status(root, service=service, include_observation=False)
        if current.get("pid") == pid:
            if current["ready"]:
                return current
            if not current["running"] or current["state"] == "FAILED":
                raise RuntimeError(f"Nav2 startup failed: {current.get('error', current['state'])}")
        elif child is None:
            raise RuntimeError("Nav2 supervisor identity changed while waiting for readiness")
        if child is not None and child.poll() is not None:
            raise RuntimeError(f"Nav2 startup failed; see {_paths(root, service)['work']}")
        time.sleep(.1)
    reason = current.get("readiness_probe", {}).get("reason", "READINESS_UNAVAILABLE")
    raise RuntimeError(f"Nav2 readiness timeout ({reason}); see {_paths(root, service)['work']}")


def start(root, *, ros_domain_id=74, service="navigation"):
    paths = _paths(root, service)
    with _lock(paths):
        return demand.manual_start(paths, lambda: _start_locked(root, ros_domain_id=ros_domain_id, service=service))


def acquire(root, *, consumer_pid=None, consumer_process_start=None, service="navigation", cancel_event=None):
    paths = _paths(root, service)
    with _lock(paths):
        return demand.acquire(paths, lambda: status(root, service=service, include_observation=False), lambda: _start_locked(root, service=service),
                              lambda: _stop_locked(root, service=service), consumer_pid=consumer_pid,
                              consumer_process_start=consumer_process_start,
                              cancelled=None if cancel_event is None else cancel_event.is_set)


def release(root, lease, *, service="navigation"):
    paths = _paths(root, service)
    with _lock(paths):
        return demand.release(paths, lease, lambda: status(root, service=service, include_observation=False), lambda: _stop_locked(root, service=service))


def release_consumer(root, pid, process_start, *, service="navigation"):
    paths = _paths(root, service)
    with _lock(paths):
        return demand.release_consumer(paths, pid, process_start, lambda: status(root, service=service, include_observation=False), lambda: _stop_locked(root, service=service))


def _start_locked(root, *, ros_domain_id=74, service="navigation"):
    paths = _paths(root, service)
    control = _resolved_control(root)
    full = control.navigation.full_nav2_enabled
    previous = _read_json(paths["state"])
    if _owned(previous, root):
        if previous.get("ros_domain_id") != ros_domain_id:
            raise RuntimeError("Nav2 is already running in a different ROS domain")
        return _wait_ready(root, previous["pid"], service=service)
    if previous.get("root") == str(root) and _children_alive(previous):
        raise RuntimeError("Nav2 previous session still has live children; refusing duplicate start")
    dependencies = [paths["prefix"] / "bin" / "python", paths["params"],
                    root / "conf" / "nav2_fastdds.xml",
                    paths["prefix"] / "lib" / "nav2_planner" / "planner_server",
                    paths["prefix"] / "lib" / "libnav2_smac_planner.so",
                    paths["prefix"] / "lib" / "nav2_lifecycle_manager" / "lifecycle_manager"]
    if service == "following":
        dependencies = [paths["prefix"] / "bin/python", paths["params"],
            root / "conf/nav2_fastdds.xml", paths["following"] / "lib/opennav_following/opennav_following",
            paths["prefix"] / "lib/nav2_lifecycle_manager/lifecycle_manager"]
    elif full:
        dependencies += [paths["bt"],
                         paths["prefix"] / "lib" / "nav2_controller" / "controller_server",
                         paths["prefix"] / "lib" / "nav2_behaviors" / "behavior_server",
                         paths["prefix"] / "lib" / "nav2_bt_navigator" / "bt_navigator",
                         paths["prefix"] / "lib" / "libmppi_controller.so",
                         paths["prefix"] / "lib" / "libnav2_rotation_shim_controller.so",
                         paths["overlay"] / "lib" / "libr2b4_nav2_wheel_adapter.so",
                         paths["frontier"] / "lib/explore_lite/explore", paths["frontier_params"]]
    for dependency in dependencies:
        if not dependency.is_file():
            raise RuntimeError(f"Nav2 dependency missing: {dependency}")
    if paths["socket"].exists() and not _remove_owned_socket(paths, previous, root):
        raise RuntimeError(f"Nav2 socket already exists: {paths['socket']}")
    paths["status"].unlink(missing_ok=True)
    with (paths["work"] / "supervisor.log").open("a") as log:
        child = subprocess.Popen([sys.executable, "-m", "tools.nav2_planner", "__supervise",
            "--root", str(root), "--ros-domain-id", str(ros_domain_id), "--service", service], cwd=root,
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        return _wait_ready(root, child.pid, child, service=service)
    except BaseException:
        if child.poll() is None:
            current = _read_json(paths["state"])
            if current.get("pid") == child.pid and _owned(current, root):
                _stop_owned(paths, current, root)
            else:
                child.terminate()
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    # Popen created this dedicated group in this call.
                    os.killpg(child.pid, signal.SIGKILL)
        child.wait(timeout=1)
        raise

def _stop_owned(paths, state, root):
    if not _owned(state, root):
        return
    pid = state["pid"]
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    deadline = time.monotonic()+5
    while time.monotonic() < deadline and _owned(state, root):
        time.sleep(.05)
    latest = _read_json(paths["state"])
    if latest.get("pid") == pid and latest.get("process_start") == state.get("process_start"):
        state = latest
    forced = _owned(state, root)
    if forced:
        # Rechecked identity includes the dedicated process group.
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    deadline = time.monotonic()+1
    while time.monotonic() < deadline:
        if not _owned(state, root) and not _children_alive(state):
            break
        time.sleep(.05)
    else:
        raise RuntimeError("Nav2 shutdown deadline exceeded")
    _remove_owned_socket(paths, state, root)
    if forced:
        current = _read_json(paths["state"])
        if current.get("pid") == pid and current.get("process_start") == state.get("process_start"):
            current.update(state="STOPPED", forced_shutdown=True)
            _write_json(paths["state"], current)


def stop(root, *, service="navigation"):
    paths = _paths(root, service)
    with _lock(paths):
        return demand.manual_stop(paths, lambda: status(root, service=service, include_observation=False), lambda: _stop_locked(root, service=service))


def _stop_locked(root, *, service="navigation"):
    paths = _paths(root, service)
    state = _read_json(paths["state"])
    if _owned(state, root):
        _stop_owned(paths, state, root)
    elif state.get("state") in ("RUNNING", "STARTING", "RESTARTING"):
        raise RuntimeError("Nav2 process identity lost; refusing to signal unverified process")
    else:
        _remove_owned_socket(paths, state, root)
    return status(root, service=service, include_observation=False)

def _stop_children(children):
    """One grace period for the whole group, then one bounded reap period."""
    for child in reversed(children):
        if child.poll() is None:
            child.terminate()
    deadline = time.monotonic()+2
    for child in reversed(children):
        try:
            child.wait(timeout=max(0., deadline-time.monotonic()))
        except subprocess.TimeoutExpired:
            pass
    for child in reversed(children):
        if child.poll() is None:
            child.kill()
    deadline = time.monotonic()+1
    pending = []
    for child in reversed(children):
        try:
            child.wait(timeout=max(0., deadline-time.monotonic()))
        except subprocess.TimeoutExpired:
            pending.append(child.pid)
    return pending


def _supervise(root, ros_domain_id, *, service="navigation"):
    paths = _paths(root, service)
    stopped = False

    def request_stop(_signal, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    state = {"state": "STARTING", "pid": os.getpid(), "process_start": _process_start(os.getpid()),
             "root": str(root), "ros_domain_id": ros_domain_id, "service": service, "motor_authority": False,
             "lifecycle_owner": "nav2_lifecycle_manager", "children": [], "child_process_starts": {}}
    _write_json(paths["state"], state)
    children, logs = [], []
    last_probe = dict(ready=False, reason="READINESS_NOT_PROBED")

    def preserve_readiness_failure(reason):
        # Keep the last bounded startup evidence before stopping the group.
        # Never read passive diagnostics on startup, recovery or cleanup.
        state["readiness_failure"] = dict(reason=reason,
            observed_monotonic_ns=time.monotonic_ns(), probe=last_probe,
            passive_snapshot="NOT_REQUIRED_FOR_READINESS")
        # Publish with the existing state update after children are reaped.
        # Optional failure evidence must never delay shutdown on SD fsync.

    try:
        os.nice(10)
        state["cpus"] = _apply_ros_affinity(root, "planner")
        resolved = _resolved_config(root)
        control = resolved.runtime.composition.live_control.control
        full = control.navigation.full_nav2_enabled
        state["mode"] = "FOLLOWING" if service == "following" else "NAVIGATION" if full else "PLANNER"
        radius = _write_geometry(paths, control)
        env = _navigation_environment(paths, root)
        env.update(ROS_DOMAIN_ID=str(ros_domain_id), ROS_LOG_DIR=str(paths["work"] / "ros_logs"))
        robot_geometry = {"body_bounds_m": resolved.lidar.safety_body_bounds_m,
                          "padding_m": max(control.navigation.footprint_safety_margin_m,
                                           control.lidar_safety.minimum_clearance_m),
                          "lidar_xy_m": [resolved.lidar.matcher.lidar_x_offset_m,
                                         resolved.lidar.matcher.lidar_y_offset_m]}
        limits = control.operational_constraints
        controller_limits = (limits.max_v_mps, -min(.20, limits.max_v_mps), limits.max_omega_rad_s)
        commands = _commands(paths, full=full, radius=radius, robot_geometry=robot_geometry,
                             controller_limits=controller_limits, service=service,
                             person_config=_person_config(resolved) if service == "following" else None)
        restarts = attempts = 0
        while not stopped:
            state.update(state="STARTING" if restarts == 0 else "RESTARTING",
                         restarts=restarts, children=[], child_process_starts={})
            state.pop("socket_identity", None)
            # Old bridge status/endpoint cannot satisfy the new group's readiness.
            paths["socket"].unlink(missing_ok=True)
            paths["status"].unlink(missing_ok=True)
            for name, command in commands:
                log = (paths["work"] / f"{name}.log").open("a")
                logs.append(log)
                children.append(subprocess.Popen(command, cwd=root, env=env, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=subprocess.STDOUT,
                    preexec_fn=partial(_terminate_with_parent, os.getpid())))
                child = children[-1]
                state["children"].append(child.pid)
                state["child_process_starts"][str(child.pid)] = _process_start(child.pid)
                if name == "bridge":
                    state["bridge_pid"] = child.pid
            _write_json(paths["state"], state)
            ready_deadline = time.monotonic() + _STARTUP_TIMEOUT_S
            stable_since = None
            reason = ""
            while not stopped:
                if any(child.poll() is not None for child in children):
                    reason = "NAV2_CHILD_EXITED"
                    break
                if "socket_identity" not in state and paths["socket"].exists():
                    state["socket_identity"] = _socket_identity(paths["socket"])
                    _write_json(paths["state"], state)
                last_probe = probe_service(paths["socket"], pid=state["bridge_pid"], service=service)
                if last_probe["ready"]:
                    stable_since = time.monotonic() if stable_since is None else stable_since
                    if time.monotonic() - stable_since >= _RECOVERY_STABLE_S:
                        attempts = 0
                    if state["state"] != "RUNNING":
                        state["state"] = "RUNNING"
                        _write_json(paths["state"], state)
                else:
                    stable_since = None
                    if state["state"] != "RUNNING" and time.monotonic() >= ready_deadline:
                        reason = "NAV2_GROUP_READINESS_TIMEOUT"
                        break
                time.sleep(.1)
            if stopped:
                if state["state"] != "RUNNING":
                    preserve_readiness_failure("STARTUP_STOPPED_BEFORE_READY")
                break
            preserve_readiness_failure(reason)
            # One technical lifecycle owner reaps every old server and bridge
            # before rebuilding the group. SLAM/map authority remains alive.
            pending = _stop_children(children)
            if pending:
                raise RuntimeError(f"NAV2_CHILD_SHUTDOWN_TIMEOUT:{pending}")
            children.clear()
            for log in logs:
                log.close()
            logs.clear()
            if attempts >= 3:
                raise RuntimeError("NAV2_RECOVERY_EXHAUSTED:" + reason)
            restarts += 1
            attempts += 1
            state.update(state="RESTARTING", restarts=restarts, recovery_reason=reason)
            _write_json(paths["state"], state)
            deadline = time.monotonic() + .5 * attempts
            while not stopped and time.monotonic() < deadline:
                time.sleep(min(.1, max(0., deadline - time.monotonic())))
    except BaseException as exc:
        state["state"], state["error"] = "FAILED", f"{type(exc).__name__}:{exc}"[:256]
        raise
    finally:
        pending = _stop_children(children)
        for log in logs:
            log.close()
        if pending:
            state.update(state="FAILED", error=f"NAV2_CHILD_SHUTDOWN_TIMEOUT:{pending}")
        else:
            # Children have exited; no still-running bridge owns the endpoint.
            paths["socket"].unlink(missing_ok=True)
        if state["state"] != "FAILED":
            state["state"] = "STOPPED"
        _write_json(paths["state"], state)
    return 0


def main(argv=None, *, project_root=None):
    import json
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("start", "stop", "status", "__supervise"))
    parser.add_argument("--root", type=Path, default=project_root or Path(__file__).resolve().parents[1])
    parser.add_argument("--ros-domain-id", type=int, default=74)
    parser.add_argument("--service", choices=("navigation", "following"), default="navigation")
    args = parser.parse_args(argv)
    root = args.root.resolve()
    if args.operation == "__supervise":
        return _supervise(root, args.ros_domain_id, service=args.service)
    result = start(root, ros_domain_id=args.ros_domain_id, service=args.service) if args.operation == "start" else globals()[args.operation](root, service=args.service)
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
