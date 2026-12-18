"""The actual closed production configuration loads without the legacy executor."""
import os
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[3]


def test_actual_config_native_producer_and_motion_core_load_with_v3_imports_denied():
    script = r'''
import importlib.abc, sys
class DenyLegacy(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == "v3" or fullname.startswith("v3."):
            raise RuntimeError("closed config imported legacy executor: " + fullname)
sys.meta_path.insert(0, DenyLegacy())
from r2b4_orchestration.config import ConfigResolver
from r2b4_orchestration.control_config import core_config_from_native
from r2b4_hardware.peripheral_owner import NativeMeasurementPipeline
from r2b4_hardware.pico_drive_config import drive_config
from r2b4_motion.core import MotionCore
resolved = ConfigResolver.for_project(sys.argv[1]).resolve()
config_id = resolved.snapshot_id
assert len(config_id) == 64 and resolved.runtime.composition.live_control.control.navigation.full_nav2_enabled
provider = resolved.runtime.composition.motor_output
blob = drive_config(resolved, revision=provider.config_revision, timing=provider.timing)
assert blob.data[:4] == b"DRC1"
class Sink:
    def write(self, value):
        raise AssertionError("configuration probe attempted actuation")
core = MotionCore(Sink(), core_config_from_native(resolved.runtime.composition.live_control.control))
checkpoint = core.checkpoint()
assert checkpoint.engine_last_context is None and not hasattr(checkpoint, "world_model")
core.restore(checkpoint)
core.close()
assert resolved.snapshot_id == config_id
assert not any(name == "v3" or name.startswith("v3.") for name in sys.modules)
'''
    result = subprocess.run([sys.executable, "-c", script, str(ROOT)], cwd=ROOT,
        env={**os.environ, "PYTHONPATH": str(ROOT)}, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr


def test_legacy_config_imports_resolve_the_same_authority_and_types():
    from r2b4_orchestration.config import ConfigResolver
    from r2b4_orchestration.control_config import NativeControlCompositionConfig
    from r2b4_hardware.sensor_config import NativeSensorHardwareConfig
    from v3.config import ConfigResolver as legacy_resolver
    from v3.composition.native_control import NativeControlCompositionConfig as legacy_control
    from v3.composition.native_sensor_inputs import NativeSensorHardwareConfig as legacy_sensors

    assert legacy_resolver is ConfigResolver
    assert legacy_control is NativeControlCompositionConfig
    assert legacy_sensors is NativeSensorHardwareConfig
