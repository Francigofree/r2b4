"""Map export geometry and host-process ownership do not require live hardware."""

import math
import json
import hashlib
from pathlib import Path
import subprocess
import socket
import sys
from types import SimpleNamespace

import pytest

from tools import slam_toolbox


def test_slam_reclaims_only_recorded_dead_session_endpoint(tmp_path, monkeypatch):
    endpoint = tmp_path / "slam.sock"
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.bind(str(endpoint))
    sock.close()
    state = {"root": str(tmp_path), "pid": 10, "socket": str(endpoint),
             "child_process_starts": {"11": "bridge-start"},
             "socket_identity": slam_toolbox._socket_identity(endpoint)}
    starts = {11: "bridge-start"}
    monkeypatch.setattr(slam_toolbox, "_process_start", lambda pid: starts.get(pid))
    paths = {"socket": endpoint}
    assert not slam_toolbox._remove_owned_socket(paths, state, tmp_path)
    starts.clear()
    assert not slam_toolbox._remove_owned_socket(paths, dict(state, socket_identity=None), tmp_path)
    assert not slam_toolbox._remove_owned_socket(paths, dict(state, root="other"), tmp_path)
    # A replaced endpoint belongs to somebody else, even under the same name.
    assert not slam_toolbox._remove_owned_socket(paths, dict(state, socket_identity=[0, 0]), tmp_path)
    assert endpoint.exists()
    assert slam_toolbox._remove_owned_socket(paths, state, tmp_path)
    assert not endpoint.exists()


@pytest.mark.parametrize("mode", ["localization", "mapping"])
@pytest.mark.parametrize("overlay", [False, True])
def test_supervisor_selects_native_overlay_per_node_and_keeps_bridge_underlay(monkeypatch, tmp_path, mode, overlay):
    from r2b4_orchestration.config import ConfigResolver

    paths = slam_toolbox._paths(tmp_path)
    paths["work"].mkdir(parents=True)
    name = "localization_slam_toolbox_node" if mode == "localization" else "async_slam_toolbox_node"
    for prefix in (paths["prefix"], paths["solver"]):
        (prefix / "lib/slam_toolbox").mkdir(parents=True)
        (prefix / "lib/libtoolbox_common.so").write_bytes(str(prefix).encode())
    underlay = paths["prefix"] / "lib/slam_toolbox" / name
    underlay.write_bytes(b"underlay node")
    selected_node = paths["solver"] / "lib/slam_toolbox" / name if overlay else underlay
    if overlay:
        selected_node.write_bytes(b"overlay node")
    selected = ({"mode": mode, "map_id": "slam:test", "map_revision": "revision",
                 "name": "room", "initial_pose": [0., 0., 0.]}
                if mode == "localization" else None)
    monkeypatch.setattr(slam_toolbox, "_selection", lambda _: selected)
    monkeypatch.setattr(slam_toolbox.os, "nice", lambda _: None)
    monkeypatch.setattr(slam_toolbox.signal, "signal", lambda *args: None)
    monkeypatch.setattr(slam_toolbox, "_apply_ros_affinity", lambda *args: [0, 1, 2, 3])
    environment = {"CONDA_PREFIX": str(paths["prefix"]),
                   "LD_LIBRARY_PATH": str(paths["prefix"] / "lib")}
    monkeypatch.setattr(slam_toolbox, "_ros_environment", lambda *args: environment)
    resolved = SimpleNamespace(runtime=SimpleNamespace(composition=SimpleNamespace(
        live_control=SimpleNamespace(control=SimpleNamespace(admission=SimpleNamespace(
            global_pose_max_age_ns=500_000_000))))))
    monkeypatch.setattr(ConfigResolver, "for_project", lambda _: SimpleNamespace(resolve=lambda: resolved))
    launched = []

    class Child:
        def __init__(self, command, **options):
            self.pid = 1000 + len(launched)
            self.returncode = 1
            launched.append((command, options))

        def poll(self):
            return self.returncode

        def wait(self, **kwargs):
            return self.returncode

    monkeypatch.setattr(slam_toolbox.subprocess, "Popen", Child)
    # A simulated immediate child exit ends the actual supervisor launch path;
    # neither ROS nor any device is started by this test.
    assert slam_toolbox._supervise(tmp_path) == 1
    assert launched[0][0][0] == str(selected_node.resolve())
    assert launched[1][0][:3] == [str(paths["prefix"] / "bin/python"),
                                 "-m", "r2b4_hardware.slam_toolbox_bridge"]
    bridge_command = launched[1][0]
    assert bridge_command[bridge_command.index("--project-root") + 1] == str(tmp_path)
    assert all(options["env"] == environment for _, options in launched)
    state = slam_toolbox._read_json(paths["state"])
    common = selected_node.parent.parent / "libtoolbox_common.so"
    assert state["node_executable"] == str(selected_node.resolve())
    assert state["native_artifacts"] == {
        "executable": {"path": str(selected_node.resolve()),
                       "sha256": hashlib.sha256(selected_node.read_bytes()).hexdigest()},
        "common_library": {"path": str(common.resolve()),
                           "sha256": hashlib.sha256(common.read_bytes()).hexdigest()},
    }


def test_start_rejects_incomplete_native_overlay_before_launch(monkeypatch, tmp_path):
    paths = slam_toolbox._paths(tmp_path)
    for path in (paths["prefix"] / "bin/python", paths["params"],
                 paths["solver"] / "lib/slam_toolbox/async_slam_toolbox_node",
                 paths["solver"] / "lib/libr2b4_ceres_solver_plugin.so"):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"dependency")
    monkeypatch.setattr(slam_toolbox.subprocess, "Popen",
                        lambda *args, **kwargs: pytest.fail("incomplete overlay must not launch"))
    with pytest.raises(RuntimeError, match="libtoolbox_common.so"):
        slam_toolbox._start_locked(tmp_path)


def test_map_export_keeps_ros_orientation_and_unknown_cells(tmp_path):
    origin = SimpleNamespace(position=SimpleNamespace(x=-1.0, y=2.0),
                             orientation=SimpleNamespace(x=0.0, y=0.0,
                                                         z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)))
    grid = SimpleNamespace(info=SimpleNamespace(width=2, height=2, resolution=0.05, origin=origin),
                           data=[-1, 0, 100, 50])
    target = tmp_path / "room"
    slam_toolbox._write_map(grid, target)
    assert target.with_suffix(".pgm").read_bytes() == b"P5\n2 2\n255\n" + bytes([0, 205, 205, 254])
    yaml = target.with_suffix(".yaml").read_text()
    assert "image: room.pgm" in yaml
    origin_line = next(line for line in yaml.splitlines() if line.startswith("origin: "))
    values = json.loads(origin_line.removeprefix("origin: "))
    assert values[:2] == [-1.0, 2.0]
    assert math.isclose(values[2], math.pi / 2)
    # A map-server reload must keep gray 205 unknown, never reinterpret it free.
    scalars = dict(line.split(": ", 1) for line in yaml.splitlines())
    assert float(scalars["free_thresh"]) < 1 - 205 / 255 < float(scalars["occupied_thresh"])


def test_stop_rejects_reused_or_unrelated_pid(tmp_path):
    child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(10)"], start_new_session=True)
    try:
        state = {"root": str(tmp_path), "pid": child.pid,
                 "process_start": slam_toolbox._process_start(child.pid), "state": "RUNNING"}
        assert not slam_toolbox._owned_supervisor(state, tmp_path)
        slam_toolbox._stop_owned(state, tmp_path)
        assert child.poll() is None
        state["process_start"] = "wrong-generation"
        assert not slam_toolbox._owned_supervisor(state, tmp_path)
    finally:
        child.terminate()
        child.wait(timeout=2)


def test_launcher_slam_route_uses_host_cli_without_robot_commands(monkeypatch, tmp_path):
    from v3 import launcher_cli, runtime_performance

    monkeypatch.setattr(launcher_cli, "project_root", lambda: tmp_path)
    monkeypatch.setattr(runtime_performance, "apply_host_affinity", lambda *args: None)
    calls = []
    monkeypatch.setattr(slam_toolbox, "main", lambda args, *, project_root: calls.append((args, project_root)) or 0)
    assert launcher_cli.main(["slam", "status"]) == 0
    assert calls == [(["status"], Path(tmp_path))]


def test_ros_supervisors_follow_disabled_and_enabled_affinity_policy(monkeypatch, tmp_path):
    from v3 import runtime_performance
    from tools import nav2_planner
    cpus, calls = {0, 1, 2, 3}, []
    monkeypatch.setattr(slam_toolbox.os, "sched_getaffinity", lambda _: cpus)
    policy = SimpleNamespace(enabled=False, strict=True, lidar_matcher_cpus=(1, 2), planner_cpus=(1, 2))
    monkeypatch.setattr(runtime_performance, "load_runtime_affinity_config", lambda _: policy)
    monkeypatch.setattr(runtime_performance, "apply_current_affinity",
        lambda requested, **kwargs: (calls.append((requested, kwargs)), cpus.intersection_update(requested)))
    for helper in (slam_toolbox._apply_ros_affinity, nav2_planner._apply_ros_affinity):
        for role in ("lidar_matcher", "planner"):
            assert helper(tmp_path, role) == [0, 1, 2, 3]
    assert calls == []
    policy.enabled = True
    assert slam_toolbox._apply_ros_affinity(tmp_path, "lidar_matcher") == [1, 2]
    assert nav2_planner._apply_ros_affinity(tmp_path, "planner") == [1, 2]
    assert all(options["strict"] is True for _, options in calls)
