"""The physical localization edges load and preserve lineage without V3."""

from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace


ROOT = Path(__file__).resolve().parents[3]


def test_localization_edges_and_status_writer_run_with_v3_imports_denied(tmp_path):
    script = r'''
import importlib.abc, json, sys
from pathlib import Path
class NoV3(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == "v3" or fullname.startswith("v3."):
            raise AssertionError("localization edge imported V3: " + fullname)
sys.meta_path.insert(0, NoV3())
from r2b4_hardware import robot_localization_bridge, slam_toolbox_bridge
from r2b4_hardware.slam_toolbox_transport import SlamOdometryPacket
from r2b4_orchestration.status_writer import Nav2StatusWriter
from tools import slam_toolbox
packet = SlamOdometryPacket(11, 33, 8, 2_000_000_000, 3, 1., 2., .3, True, True)
person = slam_toolbox_bridge.person_odometry(packet, 99)
assert (person.source_session_id, person.source_pid, person.odom_generation,
        person.measurement_ns) == (11, 33, 3, 2_000_000_000)
target = Path(sys.argv[1]) / "slam.json"
writer = Nav2StatusWriter(target, file_mode=0o600)
try:
    slam_toolbox_bridge.publish_status(writer, {
        "last_pose_measurement_ns": packet.monotonic_ns, "state": "ACTIVE"})
finally:
    assert writer.close()
assert json.loads(target.read_text())["last_pose_measurement_ns"] == packet.monotonic_ns
assert target.stat().st_mode & 0o777 == 0o600
assert not any(name == "v3" or name.startswith("v3.") for name in sys.modules)
'''
    result = subprocess.run([sys.executable, "-c", script, str(tmp_path)], cwd=ROOT,
        capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stdout + result.stderr


def test_legacy_slam_import_keeps_the_same_bridge_and_status_writer_identity():
    from r2b4_hardware import slam_toolbox_bridge
    from r2b4_orchestration.status_writer import Nav2StatusWriter
    import v3.slam_toolbox_bridge as legacy
    from v3.nav2_diagnostics import Nav2StatusWriter as legacy_writer

    assert legacy is slam_toolbox_bridge
    assert legacy_writer is Nav2StatusWriter


def test_slam_bridge_executable_paths_keep_cli_without_loading_ros():
    for module in ("r2b4_hardware.slam_toolbox_bridge", "v3.slam_toolbox_bridge"):
        result = subprocess.run([sys.executable, "-m", module, "--help"], cwd=ROOT,
            capture_output=True, text=True, timeout=10)
        assert result.returncode == 0, result.stdout + result.stderr
        assert "--maximum-pose-age-ns" in result.stdout


def test_slam_supervisor_launches_independent_bridge_with_resolved_pose_budget(tmp_path, monkeypatch):
    from r2b4_orchestration.config import ConfigResolver
    from tools import slam_toolbox

    admission = SimpleNamespace(global_pose_max_age_ns=432_100_000)
    control = SimpleNamespace(admission=admission)
    resolved = SimpleNamespace(runtime=SimpleNamespace(composition=SimpleNamespace(
        live_control=SimpleNamespace(control=control))))
    monkeypatch.setattr(ConfigResolver, "for_project", classmethod(
        lambda cls, root: SimpleNamespace(resolve=lambda: resolved)))
    monkeypatch.setattr(slam_toolbox.signal, "signal", lambda *args: None)
    monkeypatch.setattr(slam_toolbox.os, "nice", lambda value: None)
    monkeypatch.setattr(slam_toolbox, "_process_start", lambda pid: "same-incarnation")
    monkeypatch.setattr(slam_toolbox, "_selection", lambda paths: None)
    monkeypatch.setattr(slam_toolbox, "_apply_ros_affinity", lambda root, role: [])
    monkeypatch.setattr(slam_toolbox, "_ros_environment", lambda root, prefix: {})
    paths = slam_toolbox._paths(tmp_path)
    paths["work"].mkdir(parents=True)
    commands = []

    class ExitedChild:
        def __init__(self, command, **kwargs):
            self.pid = 700 + len(commands)
            commands.append(command)

        def poll(self):
            return 7

        def wait(self, **kwargs):
            return 7

    monkeypatch.setattr(slam_toolbox.subprocess, "Popen", ExitedChild)
    # An already exited synthetic child ends supervision after command creation.
    assert slam_toolbox._supervise(tmp_path) == 1
    bridge, = (command for command in commands if "-m" in command)
    assert bridge[bridge.index("-m") + 1] == "r2b4_hardware.slam_toolbox_bridge"
    assert bridge[bridge.index("--maximum-pose-age-ns") + 1] == str(admission.global_pose_max_age_ns)
