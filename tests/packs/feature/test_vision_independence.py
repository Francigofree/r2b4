"""Production vision configuration and full service egress without the executor."""
from __future__ import annotations

from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys

import pytest

from r2b4_perception.vision_config import load_vision_config, vision_config_from_mapping


ROOT = Path(__file__).resolve().parents[3]


def test_vision_service_full_boundary_with_executor_imports_denied(tmp_path):
    probe = ROOT / "tests/support/vision_independence_probe.py"
    completed = subprocess.run([sys.executable, str(probe), str(ROOT), str(tmp_path / "service")],
        cwd=ROOT, capture_output=True, text=True, timeout=30)
    assert completed.returncode == 0, completed.stdout + completed.stderr
    result = json.loads(completed.stdout)
    assert result["status"] == "PASS" and result["v3_imports"] == 0
    assert result["owner_starts"] == result["owner_stops"] == 1


def test_vision_config_shared_by_executor_and_independent_owner():
    from v3.config import ConfigResolver
    independent = load_vision_config(ROOT)
    legacy = ConfigResolver.for_project(ROOT).resolve().runtime.sensor_inputs
    assert independent.camera_device == legacy.camera_device
    assert independent.camera_geometry == legacy.camera_geometry
    assert independent.person_detection_backend == legacy.person_detection_backend
    assert independent.person_photo_evidence == legacy.person_photo_evidence
    assert independent.maximum_frame_age_ns == legacy.inputs.camera_source.maximum_frame_age_ns
    assert independent.maximum_result_age_ns == legacy.inputs.person_detection_source.maximum_result_age_ns


@pytest.mark.parametrize("change,reason", [
    (lambda h: h["camera"]["geometry"]["intrinsic"].update(source="factory_nominal", K=None, reference_size=None, distortion_coefficients=None, distortion_model="unknown"), "empirical"),
    (lambda h: h["camera"].update(fixed_lens_position=2.), "fixed lens position"),
    (lambda h: h["camera"].update(stream_name="main"), "lores"),
    (lambda h: h["person_detection"]["photo_evidence"].update(directory="../outside"), "below"),
    (lambda h: h["person_detection"]["photo_evidence"].update(unknown=True), "unknown"),
])
def test_vision_only_config_keeps_production_and_photo_policy_validation(change, reason):
    hardware = deepcopy(json.loads((ROOT / "conf/hardver.json").read_text()))
    change(hardware)
    with pytest.raises((ValueError, TypeError), match=reason):
        vision_config_from_mapping(hardware)


@pytest.mark.parametrize("enabled", [False, True])
def test_vision_only_config_keeps_reserved_control_cpu_separate(tmp_path, enabled):
    conf = tmp_path / "conf"
    conf.mkdir()
    hardware = json.loads((ROOT / "conf/hardver.json").read_text())
    (conf / "hardver.json").write_text(json.dumps(hardware))
    (conf / "vezerles.json").write_text(json.dumps({"runtime_affinity": {
        "enabled": enabled, "strict": True, "control_cpus": [3], "vision_cpus": [3]}}))
    with pytest.raises(ValueError, match="disjoint"):
        load_vision_config(tmp_path)
