"""A draining recorder is no longer a production owner or a dependency demand."""
import os
from pathlib import Path
import subprocess
import threading
import time

from r2b4_orchestration.runtime_release import released
from v3.operator_controller import OperatorController


def test_supervisor_releases_before_process_exit_and_preserves_new_pid_file(tmp_path, monkeypatch):
    import v3.operator_controller as module
    from tools import nav2_planner

    controller = OperatorController(tmp_path)
    release_order = []
    service = type("Service", (), {"acquire": lambda self, root: {"state": {
        "running": True, "state": "RUNNING"}},
        "release": lambda self, root, lease: release_order.append("mapping")})()
    monkeypatch.setattr(controller, "_runtime_dependencies", lambda: [("slam", service)])
    monkeypatch.setattr(nav2_planner, "release_consumer",
        lambda *args, **kw: release_order.append(kw.get("service", "navigation")))
    actual_popen = subprocess.Popen
    processes = []
    unblock = tmp_path / "finish-artifact"

    def popen(command, **kwargs):
        fd = kwargs["pass_fds"][0]
        source = ("import os,time\nfrom pathlib import Path\n"
                  f"os.write({fd},b'R')\n"
                  f"while not Path({str(unblock)!r}).exists(): time.sleep(.01)\n")
        process = actual_popen([controller.python, "-c", source], **kwargs)
        processes.append(process)
        return process

    monkeypatch.setattr(module.subprocess, "Popen", popen)
    errors = []

    def transition():
        try:
            deadline = time.monotonic() + 3
            while not processes or not released(tmp_path, processes[0].pid):
                assert time.monotonic() < deadline
                time.sleep(.01)
            assert release_order == ["navigation", "following", "mapping"]
            assert processes[0].poll() is None  # Artifact still blocked.
            monkeypatch.setattr(controller, "_pid_matches", lambda pid, args: pid == processes[0].pid)
            assert not controller._runtime_owns_resources(processes[0].pid)
            controller._write_private_text(controller.runtime_pid_file, "999999")
        except BaseException as exc:
            errors.append(exc)
        finally:
            unblock.touch()

    observer = threading.Thread(target=transition)
    observer.start()
    try:
        assert controller.run_runtime_session(tmp_path / "capture.mcap", "nincs") == 0
    finally:
        unblock.touch()
        observer.join(3)
        for process in processes:
            if process.poll() is None:
                process.kill()
                process.wait(2)
    assert not errors
    assert controller.runtime_pid_file.read_text().strip() == "999999"


def test_wrong_process_incarnation_never_counts_as_release(tmp_path, monkeypatch):
    import pytest
    from r2b4_orchestration import runtime_release
    monkeypatch.setattr(runtime_release, "_process_start", lambda pid: "new-incarnation")
    runtime_release._marker(tmp_path, os.getpid(), "old-incarnation").parent.mkdir(parents=True)
    runtime_release._marker(tmp_path, os.getpid(), "old-incarnation").touch()
    assert not runtime_release.released(tmp_path, os.getpid())
    with pytest.raises(RuntimeError, match="identity changed"):
        runtime_release.acknowledge(tmp_path, os.getpid(), "old-incarnation")


def test_resident_exit_during_dependency_release_preserves_original_exit_status(tmp_path, monkeypatch):
    import v3.operator_controller as module
    from tools import nav2_planner

    controller = OperatorController(tmp_path)
    actual_popen = subprocess.Popen
    processes = []
    allow_exit = tmp_path / "release-completed"
    monkeypatch.setattr(controller, "_runtime_dependencies", lambda: [])

    def popen(command, **kwargs):
        fd = kwargs["pass_fds"][0]
        source = ("import os,time\nfrom pathlib import Path\n"
                  f"os.write({fd},b'R')\n"
                  f"while not Path({str(allow_exit)!r}).exists(): time.sleep(.005)\n"
                  "raise SystemExit(7)\n")
        process = actual_popen([controller.python, "-c", source], **kwargs)
        processes.append(process)
        return process

    def release(*args, **kwargs):
        # Force the observed live race: R was received, then the original
        # resident exits before the dependency release has completed.
        allow_exit.touch()
        assert processes[0].wait(timeout=2) == 7

    monkeypatch.setattr(module.subprocess, "Popen", popen)
    monkeypatch.setattr(nav2_planner, "release_consumer", release)
    assert controller.run_runtime_session(tmp_path / "capture.mcap", "nincs") == 7
    assert not list((tmp_path / "runtime/released_residents").glob("*"))


def test_resident_announces_release_before_a_blocked_capture_finalizer(tmp_path, monkeypatch):
    from rig import resolved_config
    from types import SimpleNamespace
    from v3.adapters.resident_command import AtomicResidentCommandGateway, ResidentCommandMailboxConfig
    from v3_process_runtime import (AsyncResidentStatusPublisher, ResidentStatusConfig,
                                   McapCaptureSession, run_v3_resident_process)

    order = []
    report = SimpleNamespace(as_dict=lambda: {"status": 0}, status=0)
    capture = McapCaptureSession("release-order", tmp_path / "capture.mcap",
                                configuration={}, project_root=tmp_path)
    monkeypatch.setattr(capture, "start", lambda: None)
    def finalize(*args, **kwargs):
        # This assertion executes at the point which could stall arbitrarily.
        assert order == ["hardware.closed", "resources.released"]
        order.append("artifact.finalized")
    monkeypatch.setattr(capture, "finalize", finalize)
    def hardware(*args, **kwargs):
        order.append("hardware.closed")
        return report
    publisher = AsyncResidentStatusPublisher(ResidentStatusConfig(tmp_path / "status.json"))
    returned = run_v3_resident_process(None, lambda _: None, lambda _: None, None,
        AtomicResidentCommandGateway(ResidentCommandMailboxConfig(tmp_path / "command.json")),
        resolved_config().runtime, publisher, approval="OFFLINE_EVIDENCE", stop_requested=lambda: True,
        capture_session=capture, run_hardware=hardware,
        resources_released=lambda: order.append("resources.released"))
    assert returned is report and order[-1] == "artifact.finalized"
