"""Passive CPU attribution and lifecycle evidence, without robot/device startup."""
from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import pytest

from tools import r2b4_cpu2 as cpu2


SPAWN = (sys.executable, "-c", "from multiprocessing.spawn import spawn_main; spawn_main(tracker_fd=3, pipe_handle=4)",
         "--multiprocessing-fork")
TRACKER = (sys.executable, "-c", "from multiprocessing.resource_tracker import main;main(3)")


def process(pid, ppid=1, *, start=None, ticks=0, comm="python3", pgrp=None):
    return dict(pid=pid, ppid=ppid, start_ticks=start or pid * 10, ticks=ticks,
                comm=comm, pgrp=pgrp or pid, session=pid, processor=0)


def module(name, *args):
    return (sys.executable, "-m", name, *map(str, args))


@pytest.fixture
def topology(tmp_path, monkeypatch):
    commands = {}
    roots = {}
    monkeypatch.setattr(cpu2, "read_argv", lambda pid: commands.get(pid, ()))
    monkeypatch.setattr(cpu2, "_cwd", lambda pid: roots.get(pid, tmp_path))
    return tmp_path, commands, roots


def test_independent_roots_override_motion_and_remain_identified_after_owner_exit(topology):
    root, commands, _ = topology
    commands.update({
        10: module("v3_process_runtime"),
        20: module("r2b4_hardware.peripheral_owner", "--project-root", root),
        21: SPAWN,
        22: SPAWN,
        23: TRACKER,
        30: module("r2b4_hardware.robot_localization_bridge", "--params", root / "conf/robot_localization.yaml"),
        31: ("/ros/lib/robot_localization/ekf_node", "--ros-args"),
        40: module("r2b4_perception.vision_owner", "--root", root),
        50: module("r2b4_orchestration.robot_runtime", "--root", root),
        51: module("r2b4_orchestration.skill_worker", "--result-fd", 3),
        60: SPAWN,  # forged label without verified ancestry
    })
    processes = {p["pid"]: p for p in [process(10), process(20, 10),
        process(21, 20, comm="r2b4-pico-drive"), process(22, 20), process(23, 20),
        process(30, 20), process(31, 30, comm="ekf_node"), process(40, 10),
        process(50), process(51, 50), process(60, comm="r2b4-pico-drive")]}
    trusted = {}
    members, _ = cpu2.classify_processes(root, processes, trusted)
    assert {pid: a["group"] for pid, a in members.items()} == {
        10: "motion_core", 20: "peripherals", 21: "pico_drive", 22: "r2b4_unidentified",
        23: "support", 30: "localization", 31: "localization", 40: "vision",
        50: "orchestration", 51: "skills"}
    assert members[31]["role"] == "localization.ekf"
    # The optional runtime and the native owner can both disappear. Previously
    # proven, still-live worker identities keep attribution after reparenting.
    del processes[10], processes[20]
    processes[21]["ppid"] = processes[22]["ppid"] = 1
    members, _ = cpu2.classify_processes(root, processes, trusted)
    assert members[21]["group"] == "pico_drive"
    processes[22]["comm"] = "r2b4-imu-acquir"
    members, _ = cpu2.classify_processes(root, processes, trusted)
    assert members[22]["group"] == "imu"
    processes[21] = process(21, start=9999, comm="r2b4-pico-drive")
    assert 21 not in cpu2.classify_processes(root, processes, trusted)[0]


def test_explicit_foreign_root_and_embedded_program_names_are_not_adopted(topology):
    root, commands, roots = topology
    commands.update({
        10: module("r2b4_perception.vision_owner", "--root", root / "other"),
        11: (sys.executable, "-c", "print('v3_process_runtime')", "v3_process_runtime"),
        12: (sys.executable, "/other/v3_process_runtime.py"),
        13: module("r2b4_orchestration.skill_worker"),
    })
    roots[13] = root / "another-checkout"
    assert not cpu2.classify_processes(root, {pid: process(pid) for pid in commands}, {})[0]


def supervisor(root, group, pid, *, start=None, service=None):
    folder, _ = cpu2.SUPERVISORS[group]
    path = root / "runtime" / folder / "supervisor.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(dict(root=str(root), pid=pid, process_start=str(start or pid * 10),
        service=service or group, state="RUNNING")))


def test_navigation_following_and_slam_are_disjoint_and_stale_supervisors_are_rejected(topology):
    root, commands, _ = topology
    processes = {}
    for group, pid in [("navigation", 100), ("following", 200), ("slam", 300)]:
        _, entry = cpu2.SUPERVISORS[group]
        commands[pid] = module(entry, "__supervise", "--root", root, "--service", group) if group != "slam" else module(
            entry, "__supervise", "--root", root)
        commands[pid + 1] = ("/ros/lib/lifecycle_manager",)
        processes.update({pid: process(pid), pid + 1: process(pid + 1, pid)})
        supervisor(root, group, pid)
    members, owners = cpu2.classify_processes(root, processes, {})
    assert all(o["verified"] for o in owners.values())
    assert {members[pid + 1]["group"] for pid in (100, 200, 300)} == {"navigation", "following", "slam"}
    supervisor(root, "following", 200, start=999)
    members, owners = cpu2.classify_processes(root, processes, {})
    assert not owners["following"]["verified"] and 201 not in members
    supervisor(root, "following", 200, service="navigation")
    assert not cpu2.classify_processes(root, processes, {})[1]["following"]["verified"]


def test_real_linux_worker_labels_are_unique_without_affinity():
    roles = ["pico-drive", "encoder-owner-process", "imu-acquire", "lidar-owner-process", "capture", "status"]
    code = ("from r2b4_orchestration.process_affinity import set_current_task_role; "
            "from pathlib import Path; import sys; "
            "[(set_current_task_role(r), print(Path('/proc/self/comm').read_text().strip())) for r in sys.argv[1:]]")
    result = subprocess.run([sys.executable, "-c", code, *roles], check=True, capture_output=True, text=True)
    assert set(result.stdout.splitlines()) == set(cpu2.WORKER_ROLES)
    assert all(len(label.encode("ascii")) <= 15 for label in result.stdout.splitlines())


def test_sampler_continues_across_exit_restart_and_pid_reuse_with_reconciled_cpu(topology, monkeypatch):
    root, commands, _ = topology
    commands.update({10: module("v3_process_runtime"),
                     20: module("r2b4_hardware.peripheral_owner", "--project-root", root),
                     21: SPAWN, 40: module("r2b4_perception.vision_owner", "--root", root),
                     11: module("v3_process_runtime")})
    # Three observation intervals of 1, 2 and 1 seconds, with a delayed sample.
    snapshots = [
        {10: process(10), 20: process(20, 10), 21: process(21, 20, comm="r2b4-lidar-owne")},
        {10: process(10, ticks=100), 20: process(20, 10, ticks=20),
         21: process(21, 20, ticks=50, comm="r2b4-lidar-owne")},
        {20: process(20, ticks=60), 21: process(21, 20, ticks=150, comm="r2b4-lidar-owne"), 40: process(40)},
        {10: process(10, start=999, ticks=9000), 11: process(11, ticks=50),
         20: process(20, ticks=80), 21: process(21, 20, ticks=200, comm="r2b4-lidar-owne"),
         40: process(40, ticks=40)},
    ]
    clock = [0.0]
    index = [0]
    def sleep(_):
        index[0] += 1
        clock[0] = [0., 1., 3., 4.][index[0]]
        if index[0] == 3:
            commands[10] = ("unrelated",)  # reused PID is not the former runtime
    monkeypatch.setattr(cpu2.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(cpu2.time, "sleep", sleep)
    monkeypatch.setattr(cpu2, "find_runtime_pid", lambda root: (10, "fixture"))
    monkeypatch.setattr(cpu2, "all_processes", lambda: snapshots[index[0]])
    core_rows = [(0, 0), (100, 0), (300, 150), (400, 250)]
    monkeypatch.setattr(cpu2, "read_cores", lambda: {c: core_rows[index[0]] for c in range(4)})
    monkeypatch.setattr(cpu2, "_threads_of", lambda pids: {})
    monkeypatch.setattr(cpu2, "pin_monitor_to_diagnostics_cpus", lambda root: {})
    monkeypatch.setattr(cpu2, "throttled", lambda: {"available": False})
    monkeypatch.setattr(cpu2, "frequencies_mhz", lambda: {})
    monkeypatch.setattr(cpu2, "temperature_c", lambda: None)
    out = root / "output"
    assert cpu2.run(root, 4, 1, output_dir=out) == 0
    report = json.loads(next(out.glob('*_summary.json')).read_text())
    samples = [json.loads(row) for row in next(out.glob('*.ndjson')).read_text().splitlines()]
    assert len(samples) == 3 and samples[-1]["t_s"] == 4
    assert samples[1]["runtime_pid"] is None and samples[-1]["runtime_pid"] is None
    assert report["measurement"]["runtime_exited_or_reused"]
    assert report["measurement"]["actual_duration_s"] == 4
    assert report["process_groups"]["lidar"]["cpu_pct_mean_one_core"] == 50
    assert report["process_groups"]["peripherals"]["cpu_pct_mean_one_core"] == 20
    assert report["process_groups"]["vision"]["cpu_pct_mean_one_core"] == 10
    assert report["process_groups"]["motion_core"]["cpu_pct_mean_one_core"] == 25
    assert report["whole_system_cpu"]["busy_mean_pct"] == 37.5  # time weighted
    assert report["core_busy"]["0"]["mean_pct"] == 37.5
    assert report["runtime_main_task"]["runqueue_wait_ms"] is None
    for sample in samples:
        groups = sample["process_groups_cpu_pct_entire_host"]
        assert sample["system_cpu_busy_pct"] == pytest.approx(
            sum(groups.values()) + sample["residual_unattributed_cpu_pct"])
    for group, metrics in report["process_groups"].items():
        assert metrics["cpu_pct_mean_one_core"] == pytest.approx(sum(
            p["cpu_pct_mean_one_core"] for p in report["system_processes"] if p["group"] == group))
    whole = report["whole_system_cpu"]
    assert whole["busy_mean_pct"] == pytest.approx(sum(
        g["cpu_pct_mean_entire_host"] for g in report["process_groups"].values()) + whole["residual_unattributed_mean_pct"])


def test_unlabeled_cpu_is_not_retroactively_assigned_to_newly_identified_worker(topology):
    root, commands, _ = topology
    commands[21] = SPAWN
    aggregate = {}
    proc = process(21)
    cpu2._process_update(aggregate, proc, cpu2._assignment("r2b4_unidentified", "worker", "unknown"), {}, 1, 50, 100, 1)
    cpu2._process_update(aggregate, proc, cpu2._assignment("imu", "acquire", "label"), {}, 1, 25, 100, 2)
    rows = [cpu2._process_report(row, 2, 100) for row in aggregate.values()]
    assert {row["group"]: row["cpu_pct_mean_one_core"] for row in rows} == {"r2b4_unidentified": 25, "imu": 12.5}
