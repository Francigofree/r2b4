"""5 Hz flight-recorder decisions replay from independent original pre-states."""
from dataclasses import replace
import json

import pytest

from rig import ROOT
from test_nav2_control_integration import _config, _guidance, _inputs
from r2b4_motion.core import MotionCore
from r2b4_motion.engine import CORE_LAYER_ORDER
from v3.capture_behavior import DecisionReplaySample
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import core_config_from_native
from v3.contracts import CommandMode
from v3.execution import ExecutionRecord
from v3.mcap_capture import McapCaptureConfig, McapCaptureConsumer
from v3.mcap_reader import McapReader, TICK_TOPIC
from v3.observation import ObservationHub
from v3.replay import ReplaySelection, replay_capture, verify_replay_result, write_replay_result


def capture_samples(path, *, transform=None, missing_tick=None):
    native = _config()
    config = core_config_from_native(native)
    core = MotionCore(OfflineMotorSink(), config)
    hub = ObservationHub()
    worker = McapCaptureConsumer("sampled-core", path,
        subscription=hub.subscribe_reliable("capture", capacity=16, required=True),
        configuration={"motion_core":config},
        config=McapCaptureConfig(mode="append_only", tick_sample_hz=5))
    active = []
    try:
        for tick in range(41):
            mode = CommandMode.STOP if 30 <= tick < 35 else CommandMode.FOLLOW_PERSON
            request = core._navigation.pending_navigation_request
            guidance = None if request is None else _guidance(request, sequence=tick+1)
            if tick == 20:
                guidance = replace(guidance, valid_until_ns=guidance.produced_ns+1)
            inputs = _inputs(native, tick, guidance, mode=mode)
            before = core.checkpoint() if tick % 10 == 0 else None
            result = core.run_tick(inputs)
            layers = {item.layer:item.output for item in result.trace.layers}
            assert "L4" not in layers and result.trace.stage_order == CORE_LAYER_ORDER
            active.append(layers["L6"].reason)
            if before is not None:
                sample = DecisionReplaySample(inputs, before, result)
                if transform is not None:
                    sample = transform(tick, sample)
                hub.publish(ExecutionRecord(inputs, result,
                    replay_sample=None if tick == missing_tick else sample), topic="v3.capture_record")
    finally:
        core.close()
        hub.close()
    captured = worker.finish()
    assert captured.complete and not captured.replay_complete
    return captured, active


def test_5hz_replay_independent_fresh_motion_expiry_stop_and_original_target_lineage(tmp_path):
    captured, reasons = capture_samples(tmp_path / "sampled.mcap")
    assert "NAV2_ACTIVE" in reasons and reasons[20] == "NAV2_STALE"
    assert captured.sample_replay_complete
    reader = McapReader(captured.path)
    assert reader.capture_integrity()["integrity"]["sample_replay_count"] == 5
    rows = [row for _, row in reader.iter_json_messages(topics=(TICK_TOPIC,))]
    assert [row["tick_id"] for row in rows] == [0, 10, 20, 30, 40]
    assert rows[0]["sample_replay"]["state_before"]["engine_last_context"] is None
    assert rows[1]["sample_replay"]["state_before"]["engine_last_context"]["tick_id"] == 9
    target = rows[1]["sample_replay"]["inputs"]["navigation_input"]["guidance"]
    assert target["target_measurement_ns"] < rows[1]["monotonic_ns"] < target["target_valid_until_ns"]
    replay = replay_capture(captured.path, project_root=ROOT)
    assert replay["status"] == "MATCH", replay.get("first_divergence")
    assert replay["continuous_state_comparison"] is False
    assert replay["reconstruction_contract"]["original_outputs_used_as_inputs"] is False
    assert replay["determinism"]["restored_checkpoint_count"] == 5
    output = write_replay_result(replay, tmp_path / "replay.json")
    assert verify_replay_result(output)["status"] == "PASS"
    selected = replay_capture(captured.path, project_root=ROOT,
        selection=ReplaySelection(start_tick_id=10, end_tick_id=20))
    assert selected["status"] == "MATCH" and selected["determinism"]["selected_tick_count"] == 2


def test_original_recorded_output_is_comparison_only_and_cannot_mask_changed_input(tmp_path):
    def change(tick, sample):
        if tick == 10:
            # Keep the actual recorded output and its before-state. Change the
            # original measured geometry to unsafe; replay must recompute STOP.
            samples = tuple(replace(item, values=tuple(replace(field, value=.01)
                if field.key.endswith("clearance_m") else field for field in item.values),
                lidar_safety=(None if item.lidar_safety is None else replace(item.lidar_safety,
                    sectors=tuple(replace(sector, clearance_m=.01) for sector in item.lidar_safety.sectors))))
                if item.kind == "lidar_safety_clearance" else item
                for item in sample.inputs.raw_devices.samples)
            return replace(sample, inputs=replace(sample.inputs,
                raw_devices=replace(sample.inputs.raw_devices, samples=samples)))
        return sample
    captured, _ = capture_samples(tmp_path / "changed-input.mcap", transform=change)
    replay = replay_capture(captured.path, project_root=ROOT)
    assert replay["status"] == "MISMATCH" and replay["first_divergence"]["tick_id"] == 10


def test_incomplete_sample_boundaries_do_not_become_a_successful_replay(tmp_path):
    from v3.mcap_replay_bridge import McapReplayBridgeError
    captured, _ = capture_samples(tmp_path / "missing.mcap", missing_tick=20)
    assert not captured.sample_replay_complete
    with pytest.raises(McapReplayBridgeError, match="CAPTURE_INCOMPLETE"):
        replay_capture(captured.path, project_root=ROOT)


def test_original_sample_boundaries_survive_the_production_capture_process(tmp_path):
    from types import SimpleNamespace
    from r2b4_motion.core import CoreStateCheckpoint
    from r2b4_motion.engine import TickInputs, TickResult
    from v3.process_sidecars import ProcessMcapCaptureSession
    from v3.replay import _decode_production_value

    original, _ = capture_samples(tmp_path / "direct.mcap")
    reader = McapReader(original.path)
    runtime = reader.first_json("/r2b4/runtime")[1]
    session = ProcessMcapCaptureSession("sampled-process", tmp_path / "process.mcap",
        configuration=runtime["configuration"], project_root=tmp_path,
        config=McapCaptureConfig(mode="append_only", tick_sample_hz=5))
    session.start()
    try:
        for _, row in reader.iter_json_messages(topics=(TICK_TOPIC,)):
            value = row["sample_replay"]
            sample = DecisionReplaySample(
                _decode_production_value(value["inputs"], TickInputs, "inputs"),
                _decode_production_value(value["state_before"], CoreStateCheckpoint, "before"),
                _decode_production_value(value["expected"], TickResult, "expected"))
            session.observe(ExecutionRecord(sample.inputs, sample.expected, replay_sample=sample))
    finally:
        output = session.finalize(SimpleNamespace(status=0, timing=None))
    assert output is not None and not session.failed
    result = replay_capture(output, project_root=ROOT)
    assert result["status"] == "MATCH" and result["determinism"]["selected_tick_count"] == 5


def test_verifier_rejects_resigned_scope_or_trace_without_original_source_proof(tmp_path):
    from v3.replay import _payload_sha256
    captured, _ = capture_samples(tmp_path / "source.mcap")
    replay = replay_capture(captured.path, project_root=ROOT)
    for key in ("scope", "trace"):
        changed = json.loads(json.dumps(replay))
        if key == "scope":
            changed["scope"]["resolved"]["last_tick_id"] = 400
        else:
            for field in ("expected_trace_sha256", "first_trace_sha256", "second_trace_sha256"):
                changed["determinism"][field] = "a"*64
        changed.pop("result_sha256")
        changed["result_sha256"] = _payload_sha256(changed)
        output = write_replay_result(changed, tmp_path / (key+".json"))
        assert verify_replay_result(output)["status"] == "FAIL"
