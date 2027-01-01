"""Host lifecycle for SLAM Toolbox; never sends robot motion commands."""

from __future__ import annotations

import argparse
from tools import ros_service_demand as demand
from contextlib import contextmanager
import ctypes
import datetime as dt
from dataclasses import replace
import fcntl
from functools import partial
import json
import hashlib
import math
import os
from pathlib import Path
import re
import signal
import stat
import subprocess
import sys
import time
import uuid
from v3.live_io_paths import runtime_mailbox_path


def _paths(root: Path) -> dict[str, Path]:
    work = root / "runtime" / "slam_toolbox"
    return {"work": work, "state": work / "supervisor.json",
            "bridge": runtime_mailbox_path(None, root, filename="slam_status.json"),
            "socket": root / "runtime" / "slam_toolbox.sock",
            "prefix": root / "runtime" / "deps" / "slam-toolbox",
            "solver": root / "runtime" / "deps" / "slam-toolbox-solver",
            "params": root / "conf" / "slam_toolbox.yaml", "maps": work / "maps",
            "selection": work / "active_map.json"}


def _node_executable(paths: dict[str, Path], mode: str) -> Path:
    name = "localization_slam_toolbox_node" if mode == "localization" else "async_slam_toolbox_node"
    overlay = paths["solver"] / "lib" / "slam_toolbox" / name
    return (overlay if overlay.is_file() else paths["prefix"] / "lib" / "slam_toolbox" / name).resolve()


def _node_artifacts(node: Path) -> dict:
    artifacts = {}
    for name, path in (("executable", node), ("common_library", node.parent.parent / "libtoolbox_common.so")):
        digest = hashlib.sha256()
        with path.open("rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
        artifacts[name] = {"path": str(path.resolve()), "sha256": digest.hexdigest()}
    return artifacts


MAP_SCHEMA = "R2B4_SLAM_MAP_V1"


def with_initial_map_pose(resolved, pose):
    """Close an explicit host startup hint into immutable, replayable config."""
    composition = resolved.runtime.composition
    live = composition.live_control
    control = live.control
    estimation = replace(control.estimation, initial_map_pose=tuple(pose))
    return replace(resolved, runtime=replace(resolved.runtime, composition=replace(composition,
        live_control=replace(live, control=replace(control, estimation=estimation)))))


def _map_name(name: str) -> str:
    if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", name):
        raise ValueError("map name must contain letters, digits, underscore or hyphen")
    return name


def _map_assets(output: Path) -> dict:
    """Hash native assets locally; never decode or duplicate the pose graph."""
    assets = {}
    for suffix in (".posegraph", ".data", ".pgm", ".yaml"):
        path = output.with_suffix(suffix)
        size = path.stat().st_size
        if not 0 < size <= 256 * 1024 * 1024:
            raise ValueError(f"invalid SLAM asset size: {path}")
        digest = hashlib.sha256()
        with path.open("rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
        assets[suffix] = {"size": size, "sha256": digest.hexdigest()}
    return assets


def _map_revision(assets: dict) -> str:
    return hashlib.sha256(json.dumps({key: assets[key] for key in (".posegraph", ".data")},
                                     sort_keys=True).encode()).hexdigest()


def read_map(output: Path) -> dict:
    """A verified single native SLAM snapshot, with no localization claim."""
    path = output.with_suffix(".json")
    if path.stat().st_size > 16 * 1024:
        raise ValueError("SLAM map metadata exceeds its bound")
    metadata = _read_json(path)
    if (metadata.get("schema") != MAP_SCHEMA or metadata.get("frame_id") != "R2B4_BOOT_ROBOT_MAP"
            or not isinstance(metadata.get("map_id"), str)
            or not re.fullmatch(r"slam:[0-9a-f]{32}", metadata["map_id"])):
        raise ValueError("map requires verified SLAM metadata; legacy exports must be saved again with SLAM")
    assets = _map_assets(output)
    if metadata.get("assets") != assets or metadata.get("map_revision") != _map_revision(assets):
        raise ValueError("SLAM map assets changed or are incomplete")
    return metadata


def finish_map_save(output: Path, map_id: str) -> dict:
    """Complete the existing native export with stable identity and integrity."""
    metadata = _read_json(output.with_suffix(".json"))
    assets = _map_assets(output)
    for suffix in assets:
        with output.with_suffix(suffix).open("rb") as handle:
            os.fsync(handle.fileno())
    metadata.update(schema=MAP_SCHEMA, map_id=map_id, map_revision=_map_revision(assets),
                    assets=assets, motor_authority=False, saved_utc=dt.datetime.now(dt.timezone.utc).isoformat())
    _write_json(output.with_suffix(".json"), metadata)
    return read_map(output)


def _selection(paths: dict) -> dict | None:
    if not paths["selection"].exists():
        return None
    selected = _read_json(paths["selection"])
    name = _map_name(selected.get("name"))
    pose = selected.get("initial_pose")
    if (selected.get("mode") not in {"mapping", "localization"}
            or type(selected.get("global_localization", False)) is not bool
            or not isinstance(pose, list) or len(pose) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in pose)):
        raise ValueError("invalid SLAM startup selection")
    metadata = read_map(paths["maps"] / name)
    if any(selected.get(key) != metadata[key] for key in ("map_id", "map_revision")):
        raise ValueError("selected SLAM map identity changed")
    return selected


def select_map(root: Path, name: str, pose=None, mode: str = "localization") -> dict:
    automatic = pose is None
    if automatic:
        if mode != "localization":
            raise ValueError("mapping resume requires an explicit initial pose")
        pose = [0., 0., 0.]  # Bootstrap only; global search withholds all poses.
    if (mode not in {"mapping", "localization"} or not isinstance(pose, (list, tuple)) or len(pose) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in pose)):
        raise ValueError("initial pose must be three finite map-frame numbers")
    paths = _paths(root)
    with _command_lock(paths):
        if status(root)["running"]:
            raise RuntimeError("stop SLAM and its V3/Nav2 consumers before changing the map")
        name = _map_name(name)
        output = paths["maps"] / name
        old = _read_json(output.with_suffix(".json"))
        if old.get("schema") is None and old.get("frame_id") == "R2B4_BOOT_ROBOT_MAP":
            # Earlier native ROS saves already contain usable serialized SLAM
            # assets. Assign identity once without importing an ATLAS format.
            finish_map_save(output, "slam:" + uuid.uuid4().hex)
        metadata = read_map(output)
        selected = {"name": name, "initial_pose": list(pose), "mode": mode,
                    "global_localization": automatic,
                    "map_id": metadata["map_id"], "map_revision": metadata["map_revision"]}
        _write_json(paths["selection"], selected)
        return {"state": "SELECTED_FOR_START", **selected, "localized": False, "motor_authority": False}


def new_map(root: Path) -> dict:
    paths = _paths(root)
    with _command_lock(paths):
        if status(root)["running"]:
            raise RuntimeError("stop SLAM before selecting a new map")
        paths["selection"].unlink(missing_ok=True)
        return {"state": "NEW_MAP_ON_START", "localized": False, "motor_authority": False}


def _read_json(path: Path) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_json(path: Path, value: dict) -> None:
    temporary = path.with_suffix(".tmp")
    with temporary.open("w", encoding="utf-8") as handle:
        os.chmod(temporary, 0o600)
        json.dump(value, handle, sort_keys=True, allow_nan=False)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(path)
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def _process_start(pid: int) -> str | None:
    try:
        value = Path(f"/proc/{pid}/stat").read_text()
        fields = value[value.rfind(")") + 2:].split()
        return None if fields[0] == "Z" else fields[19]
    except (OSError, IndexError):
        return None


def _resident_bytes(pid: int) -> int:
    try:
        return int(Path(f"/proc/{pid}/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE")
    except (OSError, ValueError, IndexError):
        return 0


def _owned_supervisor(state: dict, root: Path) -> bool:
    pid = state.get("pid")
    if type(pid) is not int or pid <= 1 or state.get("root") != str(root):
        return False
    if _process_start(pid) != state.get("process_start"):
        return False
    try:
        args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
        return (b"tools.slam_toolbox" in args and b"__supervise" in args
                and os.getpgid(pid) == pid)
    except OSError:
        return False


def _socket_identity(path):
    try:
        value = path.lstat()
        return [value.st_dev, value.st_ino] if stat.S_ISSOCK(value.st_mode) else None
    except FileNotFoundError:
        return None


def _remove_owned_socket(paths, state, root):
    # Match the existing Nav2 lifecycle rule: only a recorded own endpoint
    # whose supervisor and every identified child have exited is reclaimable.
    children = state.get("child_process_starts", {})
    identity = state.get("socket_identity")
    if (state.get("root") != str(root) or state.get("socket") != str(paths["socket"])
            or _process_start(state.get("pid")) is not None
            or not identity or not children or any(value is None for value in children.values())
            or any(_process_start(int(pid)) == started for pid, started in children.items())
            or _socket_identity(paths["socket"]) != identity):
        return False
    paths["socket"].unlink(missing_ok=True)
    return True


@contextmanager
def _command_lock(paths: dict[str, Path]):
    paths["work"].mkdir(parents=True, exist_ok=True, mode=0o700)
    with (paths["work"] / "command.lock").open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        yield


def _ros_environment(root: Path, prefix: Path) -> dict[str, str]:
    """Activate only the isolated dependency prefix, never the control Python."""
    env = os.environ.copy()
    env.update({"CONDA_PREFIX": str(prefix), "PATH": str(prefix / "bin") + os.pathsep + env.get("PATH", ""),
                "LD_LIBRARY_PATH": str(prefix / "lib") + os.pathsep + env.get("LD_LIBRARY_PATH", "")})
    setup = next((prefix / name for name in ("setup.bash", "setup.sh") if (prefix / name).is_file()), None)
    script = ('set -e; if [[ -n "$3" ]]; then source "$3" >/dev/null; '
              'else for hook in "$1"/etc/conda/activate.d/*.sh; do '
              'if [[ -f "$hook" ]]; then source "$hook" >/dev/null; fi; done; fi; '
              '"$2" -c \'import json, os; print(json.dumps(dict(os.environ)))\'')
    result = subprocess.run(["bash", "--noprofile", "--norc", "-c", script, "slam-env",
                             str(prefix), str(prefix / "bin" / "python"), str(setup) if setup else ""],
                            env=env, capture_output=True, text=True, timeout=10, check=True)
    env = json.loads(result.stdout)
    overlay = root / "runtime" / "deps" / "slam-toolbox-solver"
    env["AMENT_PREFIX_PATH"] = str(overlay) + os.pathsep + env.get("AMENT_PREFIX_PATH", "")
    # RMW's LOCALHOST mode injects SHM even when Fast DDS builtin transports
    # are disabled. Let the explicit loopback-only XML avoid stale SHM ports.
    env.update({"PYTHONPATH": str(root) + os.pathsep + env.get("PYTHONPATH", ""),
                "ROS_LOCALHOST_ONLY": "0", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SYSTEM_DEFAULT",
                "ROS_DOMAIN_ID": "74", "ROS_LOG_DIR": str(root / "runtime" / "slam_toolbox" / "ros_logs"),
                "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1",
                "NUMEXPR_NUM_THREADS": "1", "PYTHONUNBUFFERED": "1",
                "FASTRTPS_DEFAULT_PROFILES_FILE": str(root / "conf" / "ros_fastdds.xml")})
    return env


def _apply_ros_affinity(root: Path, role: str) -> list[int]:
    """ROS children follow the active policy, including scheduler-managed mode."""
    from r2b4_orchestration.runtime_performance import load_runtime_affinity_config, apply_current_affinity
    policy = load_runtime_affinity_config(root / "conf" / "vezerles.json")
    if policy.enabled:
        apply_current_affinity(getattr(policy, role + "_cpus"), role=role,
                               strict=policy.strict)
    return sorted(os.sched_getaffinity(0))


def status(root: Path) -> dict:
    paths = _paths(root)
    state = _read_json(paths["state"])
    running = _owned_supervisor(state, root)
    result = {**state, "running": running, "mode": "SLAM_TOOLBOX", "motor_authority": False,
              "state": state.get("state", "STOPPED")}
    if not running and result["state"] in {"STARTING", "RUNNING"}:
        result["state"] = "PROCESS_LOST"
    result["bridge"] = _read_json(paths["bridge"])
    bridge = result["bridge"]
    observed = bridge.get("observed_monotonic_ns")
    if not running or type(observed) is not int or not 0 <= time.monotonic_ns() - observed < 500_000_000:
        bridge["localized"] = False
    result["startup_map"] = _read_json(paths["selection"])
    return result


def start(root: Path) -> dict:
    paths = _paths(root)
    with _command_lock(paths):
        return demand.manual_start(paths, lambda: _start_locked(root))


def acquire(root):
    paths = _paths(root)
    with _command_lock(paths):
        return demand.acquire(paths, lambda: status(root), lambda: _start_locked(root), lambda: _stop_locked(root))


def release(root, lease):
    paths = _paths(root)
    with _command_lock(paths):
        return demand.release(paths, lease, lambda: status(root), lambda: _stop_locked(root))


def _start_locked(root: Path) -> dict:
    paths = _paths(root)
    previous = _read_json(paths["state"])
    if _owned_supervisor(previous, root):
        return status(root)
    if previous.get("root") == str(root) and any(
            started is not None and _process_start(int(pid)) == started
            for pid, started in previous.get("child_process_starts", {}).items()):
        raise RuntimeError("SLAM previous session still has live children")
    selected = _selection(paths)
    node = _node_executable(paths, selected["mode"] if selected else "mapping")
    for dependency in (paths["prefix"] / "bin" / "python",
                       node, node.parent.parent / "libtoolbox_common.so",
                       paths["solver"] / "lib" / "libr2b4_ceres_solver_plugin.so",
                       paths["params"]):
        if not dependency.is_file():
            raise RuntimeError(f"SLAM dependency/configuration missing: {dependency}")
    if paths["socket"].exists() and not _remove_owned_socket(paths, previous, root):
        raise RuntimeError(f"SLAM input socket already exists; inspect it before starting: {paths['socket']}")
    paths["bridge"].unlink(missing_ok=True)
    paths["maps"].mkdir(exist_ok=True)
    with (paths["work"] / "supervisor.log").open("a") as log:
        child = subprocess.Popen([sys.executable, "-m", "tools.slam_toolbox", "__supervise", "--root", str(root)],
                                 cwd=root, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        state = _read_json(paths["state"])
        if state.get("pid") == child.pid and state.get("state") == "RUNNING":
            return status(root)
        if child.poll() is not None:
            detail = state.get("error", f"supervisor exit={child.returncode}")
            raise RuntimeError(f"SLAM startup failed: {detail}; logs: {paths['work']}")
        time.sleep(0.1)
    # A partially initialized own session must not survive a failed start.
    state = _read_json(paths["state"])
    if state.get("pid") == child.pid and _owned_supervisor(state, root):
        _stop_owned(state, root)
    else:
        child.terminate()
        child.wait(timeout=5)
    raise RuntimeError("SLAM startup deadline exceeded")

def _stop_owned(state: dict, root: Path) -> None:
    if not _owned_supervisor(state, root):
        return
    pid = state["pid"]
    os.kill(pid, signal.SIGTERM)
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        if not _owned_supervisor(state, root):
            return
        time.sleep(0.1)
    # Identity and dedicated process group are rechecked immediately before kill.
    if _owned_supervisor(state, root):
        os.killpg(pid, signal.SIGKILL)


def stop(root):
    paths = _paths(root)
    with _command_lock(paths):
        return demand.manual_stop(paths, lambda: status(root), lambda: _stop_locked(root))


def _stop_locked(root: Path) -> dict:
    paths = _paths(root)
    state = _read_json(paths["state"])
    if _owned_supervisor(state, root):
        _stop_owned(state, root)
    elif state.get("state") in {"STARTING", "RUNNING"}:
        raise RuntimeError("SLAM supervisor identity lost; refusing to signal an unverified process")
    return status(root)

def _terminate_with_parent(expected_parent: int) -> None:
    """The two direct ROS children cannot outlive a killed supervisor."""
    if ctypes.CDLL(None).prctl(1, signal.SIGTERM, 0, 0, 0) != 0:
        raise OSError("Cannot set SLAM child parent-death signal")
    if os.getppid() != expected_parent:
        os.kill(os.getpid(), signal.SIGTERM)


def _supervise(root: Path) -> int:
    paths = _paths(root)
    requested = False

    def request_stop(_signum, _frame):
        nonlocal requested
        requested = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    state = {"pid": os.getpid(), "process_start": _process_start(os.getpid()), "root": str(root),
             "state": "STARTING", "started_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
             "socket": str(paths["socket"]), "children": {}, "child_process_starts": {}}
    _write_json(paths["state"], state)
    children: list[subprocess.Popen] = []
    logs = []
    try:
        # SLAM's posteriors have a source deadline; keep them below control
        # priority without starving them behind simultaneous host/Nav2 work.
        os.nice(5)
        state["cpus"] = _apply_ros_affinity(root, "lidar_matcher")
        env = _ros_environment(root, paths["prefix"])
        from r2b4_orchestration.config import ConfigResolver
        resolved = ConfigResolver.for_project(root).resolve()
        maximum_pose_age_ns = resolved.runtime.composition.live_control.control.admission.global_pose_max_age_ns
        selected = _selection(paths)
        state.update(map_id=selected["map_id"] if selected else "slam:" + uuid.uuid4().hex,
                     map_revision=selected["map_revision"] if selected else None,
                     slam_mode=selected["mode"] if selected else "mapping")
        node = _node_executable(paths, state["slam_mode"])
        state.update(node_executable=str(node), native_artifacts=_node_artifacts(node))
        _write_json(paths["state"], state)
        commands = {
            "node": [str(node),
                     "--ros-args", "--params-file", str(paths["params"]), "-p", "use_sim_time:=false",
                     "-p", "mode:=" + state["slam_mode"]],
            "bridge": [str(paths["prefix"] / "bin" / "python"), "-m", "r2b4_hardware.slam_toolbox_bridge",
                       "--socket", str(paths["socket"]), "--status-path", str(paths["bridge"]),
                       "--project-root", str(root),
                       "--maximum-pose-age-ns", str(maximum_pose_age_ns),
                       "--output-dir", str(paths["work"]), "--map-id", state["map_id"],
                       "--slam-mode", state["slam_mode"]],
        }
        if selected:
            commands["bridge"].extend(["--restore-map", str(paths["maps"] / selected["name"]),
                "--initial-pose", *map(str, selected["initial_pose"])])
            if selected.get("global_localization"):
                commands["bridge"].append("--global-localization")
        for name, command in commands.items():
            log = (paths["work"] / f"{name}.log").open("a")
            logs.append(log)
            child = subprocess.Popen(command, cwd=root, env=env, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT,
                                     preexec_fn=partial(_terminate_with_parent, os.getpid()))
            children.append(child)
            state["children"][name] = child.pid
            state["child_process_starts"][str(child.pid)] = _process_start(child.pid)
            _write_json(paths["state"], state)
        deadline = time.monotonic() + 10
        while not requested:
            failed = next((child for child in children if child.poll() is not None), None)
            if failed is not None:
                raise RuntimeError(f"SLAM child exited: pid={failed.pid} exit={failed.returncode}")
            if sum(_resident_bytes(child.pid) for child in children) > 768 * 1024 * 1024:
                raise RuntimeError("SLAM resident memory budget exceeded (768 MiB)")
            if state["state"] == "STARTING":
                if paths["socket"].exists():
                    state["socket_identity"] = _socket_identity(paths["socket"])
                    state["state"] = "RUNNING"
                    _write_json(paths["state"], state)
                elif time.monotonic() >= deadline:
                    raise RuntimeError("SLAM bridge did not create its input socket")
            time.sleep(0.25)
        state["state"] = "STOPPED"
    except Exception as exc:
        state.update(state="FAILED", error=str(exc))
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate()
        deadline = time.monotonic() + 5
        for child in children:
            try:
                child.wait(timeout=max(0.01, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=1)
        for log in logs:
            log.close()
        try:
            if state.get("socket_identity") and _socket_identity(paths["socket"]) == state["socket_identity"]:
                paths["socket"].unlink()
        except FileNotFoundError:
            pass
        state["stopped_utc"] = dt.datetime.now(dt.timezone.utc).isoformat()
        _write_json(paths["state"], state)
    return 1 if state["state"] == "FAILED" else 0


def _write_map(grid, output: Path) -> None:
    width, height = int(grid.info.width), int(grid.info.height)
    if width <= 0 or height <= 0 or width * height != len(grid.data):
        raise RuntimeError("SLAM returned an empty or malformed occupancy grid")
    # ROS occupancy starts at the lower left; PGM rows start at the top left.
    rows = bytearray()
    for y in range(height - 1, -1, -1):
        for x in range(width):
            value = grid.data[y * width + x]
            rows.append(205 if value < 0 or 25 < value < 65 else (0 if value >= 65 else 254))
    output.with_suffix(".pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode("ascii") + rows)
    origin = grid.info.origin
    q = origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    output.with_suffix(".yaml").write_text(
        f"image: {output.name}.pgm\nmode: trinary\nresolution: {grid.info.resolution}\n"
        f"origin: [{origin.position.x}, {origin.position.y}, {yaw}]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")


def _ros_save(output: Path) -> int:
    # Imports only run in the isolated ROS Python subprocess.
    import rclpy
    from nav_msgs.srv import GetMap
    from slam_toolbox.srv import SerializePoseGraph

    rclpy.init()
    node = rclpy.create_node("r2b4_slam_save")
    try:
        def call(service_type, name, request):
            client = node.create_client(service_type, name)
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError(f"SLAM service unavailable: {name}")
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            if not future.done() or future.exception() is not None:
                raise RuntimeError(f"SLAM service failed/deadline exceeded: {name}")
            return future.result()

        grid = call(GetMap, "/slam_toolbox/dynamic_map", GetMap.Request()).map
        if not grid.data:
            raise RuntimeError("SLAM has not produced a map")
        request = SerializePoseGraph.Request()
        request.filename = str(output)
        result = call(SerializePoseGraph, "/slam_toolbox/serialize_map", request)
        if result.result != 0:
            raise RuntimeError(f"SLAM pose graph serialization failed: result={result.result}")
        _write_map(grid, output)
        _write_json(output.with_suffix(".json"), {
            "frame_id": grid.header.frame_id,
            "stamp_sec": grid.header.stamp.sec, "stamp_nanosec": grid.header.stamp.nanosec,
            "width": grid.info.width, "height": grid.info.height,
            "resolution_m": grid.info.resolution, "motor_authority": False})
        print(json.dumps({"state": "SAVED", "output": str(output)}))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def save(root: Path, name: str | None) -> dict:
    paths = _paths(root)
    name = name or dt.datetime.now(dt.timezone.utc).strftime("map_%Y%m%dT%H%M%SZ")
    _map_name(name)
    with _command_lock(paths):
        current = status(root)
        if not current["running"]:
            raise RuntimeError("SLAM is not running")
        if current.get("slam_mode") != "mapping":
            raise RuntimeError("SLAM localization mode cannot serialize; the selected native map is already durable")
        output = paths["maps"] / name
        if any(paths["maps"].glob(name + ".*")):
            raise ValueError(f"Map output already exists: {output}")
        env = _ros_environment(root, paths["prefix"])
        result = subprocess.run([str(paths["prefix"] / "bin" / "python"), "-m", "tools.slam_toolbox",
                                 "__save", "--root", str(root), "--output", str(output)],
                                cwd=root, env=env, capture_output=True, text=True, timeout=45)
        if result.returncode:
            raise RuntimeError(f"SLAM save failed: {result.stderr.strip() or result.stdout.strip()}")
        metadata = finish_map_save(output, current["map_id"])
        return {"state": "SAVED", "output": str(output),
                "map_id": metadata["map_id"], "map_revision": metadata["map_revision"],
                "files": sorted(str(path) for path in paths["maps"].glob(name + ".*"))}


def parser(*, private: bool = False) -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(prog="r slam", description=__doc__)
    choices = ("start", "status", "stop", "save", "load", "new")
    result.add_argument("operation", choices=choices + (("__supervise", "__save") if private else ()))
    result.add_argument("--output", help="save map basename under runtime/slam_toolbox/maps")
    result.add_argument("--map", help="saved map basename to select for subsequent starts")
    result.add_argument("--initial-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"),
                        help="explicit map-frame localization hint; never a localization result")
    result.add_argument("--mode", choices=("mapping", "localization"))
    result.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1], help=argparse.SUPPRESS)
    return result


def main(argv=None, *, project_root=None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    args = parser(private=bool(raw and raw[0] in {"__supervise", "__save"})).parse_args(raw)
    root = Path(project_root or args.root).resolve()
    try:
        if args.operation == "__supervise":
            return _supervise(root)
        if args.operation == "__save":
            return _ros_save(Path(args.output))
        if args.output is not None and args.operation != "save":
            raise ValueError("--output is only valid with save")
        if args.operation == "load":
            if args.map is None:
                raise ValueError("load requires --map; omit --initial-pose for global localization")
            value = select_map(root, args.map, args.initial_pose, args.mode or "localization")
        else:
            if args.map is not None or args.initial_pose is not None or args.mode is not None:
                raise ValueError("--map, --initial-pose and --mode are only valid with load")
            action = {"start": start, "status": status, "stop": stop, "new": new_map}.get(args.operation)
            value = action(root) if action else save(root, args.output)
        print(json.dumps(value, sort_keys=True, indent=2))
        return 0
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
