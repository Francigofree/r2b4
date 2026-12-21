"""Host session lifecycle with simulated services; never starts robot hardware."""
from types import SimpleNamespace
import os

import pytest

from v3.operator_controller import OperatorController


@pytest.mark.parametrize("release_error", [False, True])
def test_runtime_supervisor_releases_consumers_after_resident_closes(tmp_path, monkeypatch, release_error):
    import v3.operator_controller as module
    from tools import nav2_planner, ros_service_demand

    calls = []
    state = {"running": True, "state": "RUNNING"}
    def release(root, lease):
        calls.append("slam.release")
        if release_error:
            raise OSError("service cleanup failed")
    slam = SimpleNamespace(acquire=lambda root: calls.append("slam.acquire") or {"state": state}, release=release)
    controller = OperatorController(tmp_path)
    monkeypatch.setattr(controller, "_runtime_dependencies", lambda: [("slam", slam)])
    monkeypatch.setattr(ros_service_demand, "_process_start", lambda pid: "resident-incarnation")
    monkeypatch.setattr(nav2_planner, "release_consumer", lambda root, pid, start, **kwargs: calls.append("following.release" if kwargs else "nav2.release"))

    class Resident:
        pid, returncode = 123, None
        def poll(self):
            return self.returncode
        def wait(self, **kwargs):
            calls.append("resident.close")
            self.returncode = 0
            return 0

    monkeypatch.setattr(module.subprocess, "Popen", lambda *a, **kw: calls.append("resident.start") or Resident())
    if release_error:
        with pytest.raises(OSError, match="service cleanup failed"):
            controller.run_runtime_session(tmp_path / "capture.mcap", "nincs")
    else:
        assert controller.run_runtime_session(tmp_path / "capture.mcap", "nincs") == 0
    assert calls == ["slam.acquire", "resident.start", "resident.close", "nav2.release", "following.release", "slam.release"]


def test_runtime_boot_does_not_activate_navigation_but_explicit_prepare_demands_it(monkeypatch):
    from pathlib import Path
    from tools import nav2_planner
    controller = OperatorController(Path(__file__).resolve().parents[3])
    assert [name for name, service in controller._runtime_dependencies()] == ["slam"]
    calls = []
    monkeypatch.setattr(controller, "_runtime_pid", lambda: os.getpid())
    monkeypatch.setattr(nav2_planner, "acquire", lambda root, **kwargs: calls.append(kwargs))
    controller.prepare_navigation()
    from tools.ros_service_demand import _process_start
    assert calls == [{"consumer_pid": os.getpid(), "consumer_process_start": _process_start(os.getpid())}]


@pytest.mark.parametrize("stopped", [False, True])
def test_phase_release_requires_stop_and_removes_only_current_resident_demand(tmp_path, monkeypatch, stopped):
    from tools import nav2_planner, ros_service_demand
    controller = OperatorController(tmp_path)
    calls = []
    state = {"mission": {"mode": "STOP" if stopped else "FOLLOW_PERSON"},
             "enabled": not stopped, "left_output": 0, "right_output": 0}
    monkeypatch.setattr(controller, "live_runtime_status", lambda: state)
    monkeypatch.setattr(controller, "_runtime_pid", lambda: 123)
    monkeypatch.setattr(ros_service_demand, "_process_start", lambda pid: "resident")
    monkeypatch.setattr(nav2_planner, "release_consumer", lambda root, pid, start, **kw: calls.append((pid,start,kw)))
    if stopped:
        controller.release_navigation(following=True)
        assert calls == [(123,"resident",{"service":"following"})]
    else:
        with pytest.raises(RuntimeError, match="stationary STOP"):
            controller.release_navigation(following=True)
        assert not calls


def test_failed_localization_start_never_opens_the_resident(tmp_path, monkeypatch):
    import v3.operator_controller as module
    def failed(root):
        raise RuntimeError("LOCALIZATION_UNAVAILABLE")
    controller = OperatorController(tmp_path)
    monkeypatch.setattr(controller, "_runtime_dependencies", lambda: [("slam", SimpleNamespace(acquire=failed))])
    monkeypatch.setattr(module.subprocess, "Popen", lambda *a, **kw: pytest.fail("resident started without localization"))
    with pytest.raises(RuntimeError, match="LOCALIZATION_UNAVAILABLE"):
        controller.run_runtime_session(tmp_path / "capture.mcap", "nincs")


@pytest.mark.parametrize("terminal", ["COMPLETED", "FAILED"])
def test_cli_roomcruise_runs_saved_skill_and_checks_its_proven_result(tmp_path, monkeypatch, terminal):
    from v3 import interface_cli, launcher_cli, runtime_performance

    calls = []

    class Interface:
        def execute(self, action, **parameters):
            calls.append((action, parameters))
            if action == "skill.run":
                return {"run_id": "own", "state": "STARTING"}
            assert action == "skill.status"
            return {"run_id": "own", "state": "SUCCEEDED", "result": {"status": terminal}}

    monkeypatch.setattr(interface_cli, "RobotInterface", lambda **kwargs: Interface())
    monkeypatch.setattr(launcher_cli, "project_root", lambda: tmp_path)
    monkeypatch.setattr(runtime_performance, "apply_host_affinity", lambda *args: None)
    assert launcher_cli.main(["rc", "60", "c", "full"]) == (0 if terminal == "COMPLETED" else 1)
    assert calls == [
        ("skill.run", {"name": "room_cruise", "parameters": {
            "duration_s": 60.0, "capture_mode": "full", "capture_hz": 5, "capture": True}}),
        ("skill.status", {"run_id": "own"}),
    ]


@pytest.mark.parametrize("seconds", [0, 60])
def test_failed_roomcruise_invocation_does_not_claim_a_runtime(tmp_path, monkeypatch, seconds):
    from v3 import interface_cli, launcher_cli, runtime_performance

    calls = []

    class Interface:
        def execute(self, action, **parameters):
            calls.append(action)
            return {"state": "FAILED", "error": "ADMISSION_FAILED"}

    monkeypatch.setattr(interface_cli, "RobotInterface", lambda **kwargs: Interface())
    monkeypatch.setattr(launcher_cli, "project_root", lambda: tmp_path)
    monkeypatch.setattr(runtime_performance, "apply_host_affinity", lambda *args: None)
    assert launcher_cli.main(["rc", str(seconds), "c", "full"]) == 1
    assert calls == ["skill.run"]
