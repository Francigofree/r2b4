"""World-free production decisions and original external-person authority."""
from dataclasses import replace
import os
import pickle
import subprocess
import sys

import pytest

from rig import ROOT
from test_nav2_control_integration import _config, _guidance, _inputs, _layers, _zero
from r2b4_motion.core import MotionCore
from r2b4_motion.contracts import CommandMode, DataField, NavigationStatus, QualityState, TickContext
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import core_config_from_native


def test_core_cold_import_checkpoint_and_restore_with_v3_imports_denied(tmp_path):
    config = core_config_from_native(_config())
    config_path = tmp_path / "core-config.pkl"
    config_path.write_bytes(pickle.dumps(config))
    script = """
import importlib.abc, pickle, sys
class DenyLegacy(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'v3' or fullname.startswith('v3.'):
            raise RuntimeError('Motion Core imported legacy executor: '+fullname)
sys.meta_path.insert(0, DenyLegacy())
from r2b4_motion.core import MotionCore
class Sink:
    def write(self, value): pass
with open(sys.argv[1], 'rb') as stream: config=pickle.load(stream)
core=MotionCore(Sink(),config)
checkpoint=core.checkpoint()
assert checkpoint.engine_last_context is None
assert not hasattr(checkpoint,'world_model')
assert not hasattr(config,'world_model') and not hasattr(config,'navigation')
core.restore(checkpoint)
core.close()
assert not any(k == 'v3' or k.startswith('v3.') for k in sys.modules)
"""
    result = subprocess.run([sys.executable, "-c", script, str(config_path)], cwd=ROOT,
        env={**os.environ, "PYTHONPATH": str(ROOT)}, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize("changed", ["expiry", "target", "worker", "translation"])
def test_face_uses_original_person_identity_and_cannot_translate_or_renew(changed):
    native = _config()
    writer = OfflineMotorSink()
    core = MotionCore(writer, core_config_from_native(native))
    first = core.run_tick(_inputs(native, 0, mode=CommandMode.FACE_PERSON))
    assert "L4" not in _layers(first)
    request = core._navigation.pending_navigation_request
    guidance = _guidance(request, v_mps=0., omega_rad_s=.5,
        target_id="person-1:tracker1", target_measurement_ns=request.context.monotonic_ns,
        target_valid_until_ns=request.context.monotonic_ns+350_000_000)
    accepted = core.run_tick(_inputs(native, 1, guidance, mode=CommandMode.FACE_PERSON))
    assert _layers(accepted)["L6"].status is NavigationStatus.ACTIVE
    assert _layers(accepted)["L8"].requested_v_mps == 0.
    checkpoint = core.checkpoint()
    repeated = MotionCore(OfflineMotorSink(), core.config)
    repeated.restore(checkpoint)
    if changed == "expiry":
        inputs = _inputs(native, 2, replace(guidance, valid_until_ns=1_030_000_000), mode=CommandMode.FACE_PERSON)
    else:
        change = {"target": {"target_id":"person-2:tracker1"},
            "worker": {"worker_generation":guidance.worker_generation+1},
            "translation": {"v_mps":.1}}[changed]
        inputs = _inputs(native, 2, replace(guidance, command_sequence=2,
            produced_ns=1_030_000_000, **change), mode=CommandMode.FACE_PERSON)
    rejected = core.run_tick(inputs)
    assert repeated.run_tick(inputs) == rejected
    assert _layers(rejected)["L6"].status is not NavigationStatus.ACTIVE
    _zero(rejected)
    assert len(writer.writes) == 3
    core.close()
    repeated.close()


def test_core_restart_and_control_gap_do_not_reset_external_odometry_epoch():
    native = _config()
    epoch = 4242

    def inputs(tick, *, gap_ns=0):
        value = _inputs(native, tick)
        samples = []
        for sample in value.raw_devices.samples:
            fields = {field.key: field.value for field in sample.values}
            if sample.kind == "local_odometry":
                fields.update(owner_generation=str(epoch), odometry_generation=epoch)
            elif sample.kind == "lidar_pose" and "slam_generation" in fields:
                fields["slam_generation"] = epoch
            samples.append(replace(sample, values=tuple(DataField(k,v) for k,v in fields.items())))
        if gap_ns:
            # Same original samples, later control decision: no fabricated
            # measurement is needed to exercise a control-clock interruption.
            context = TickContext(tick, value.context.monotonic_ns+gap_ns)
            value = replace(value, context=context, command=replace(value.command, context=context),
                navigation_input=replace(value.navigation_input, context=context),
                raw_devices=replace(value.raw_devices, context=context))
        return replace(value, raw_devices=replace(value.raw_devices, samples=tuple(samples)))

    core = MotionCore(OfflineMotorSink(), core_config_from_native(native))
    first = core.run_tick(inputs(0))
    assert _layers(first)["L3"].localization_quality.generation == epoch
    held = core.run_tick(inputs(1, gap_ns=native.estimation.max_dt_ns+1))
    quality = _layers(held)["L3"].localization_quality
    assert quality.generation == epoch and not quality.local_pose_continuous
    assert quality.local_translation is QualityState.LOST
    _zero(held)
    core.close()
    restarted = MotionCore(OfflineMotorSink(), core_config_from_native(native))
    assert _layers(restarted.run_tick(inputs(20)))["L3"].localization_quality.generation == epoch
    restarted.close()
