"""Replay independent recorded Motion Core decisions from the original MCAP.

Each retained sample restores its own state immediately before its decision.
Missing ticks stay missing: neither time interpolation nor output feedback is
used. This module owns offline execution only, with an in-memory final sink.
"""
from __future__ import annotations

import hashlib
from pathlib import Path
from collections.abc import Mapping

from .capture_encoding import encode_value
from .mcap_reader import RUNTIME_TOPIC, TICK_TOPIC

SAMPLED_REPLAY_SCHEMA = "R2B4_MOTION_CORE_SAMPLED_REPLAY_V1"
SAMPLED_REPLAY_SCOPE = "independent sampled core decisions"


class _OfflineFinalSink:
    """Constant-space sink with no device, transport or hardware capability."""
    def __init__(self):
        self.last = None
        self.count = 0

    def write(self, actuation):
        self.last = actuation
        self.count += 1


def _update_digest(digest, value):
    from .mcap_capture import _json_bytes
    encoded = _json_bytes(encode_value(value))
    digest.update(len(encoded).to_bytes(8, "little"))
    digest.update(encoded)


def _includes(tick, stamp, window):
    return ((window.requested_start_tick_id is None or tick >= window.requested_start_tick_id)
        and (window.requested_end_tick_id is None or tick <= window.requested_end_tick_id)
        and (window.requested_start_ns is None or stamp >= window.requested_start_ns)
        and (window.requested_end_ns is None or stamp <= window.requested_end_ns))


def replay_sampled_mcap(reader, final, *, window, project_root=None,
                        capture_source_manifest_path=None, authority_sha256=None,
                        verify_authority_unchanged=True):
    """Run the current production core twice from each original pre-state."""
    from r2b4_motion.core import CoreConfig, CoreStateCheckpoint, MotionCore
    from r2b4_motion.engine import CORE_LAYER_ORDER, TickInputs, TickResult
    from .replay import (_decode_production_value, _first_value_difference,
        _payload_sha256, _source_first_evidence, V3ReplayError)

    runtime_pair = reader.first_json(RUNTIME_TOPIC)
    runtime = runtime_pair[1] if runtime_pair else None
    configuration = runtime.get("configuration") if isinstance(runtime, Mapping) else None
    if not isinstance(configuration, Mapping) or "motion_core" not in configuration:
        raise V3ReplayError("sampled replay requires the captured Motion Core configuration")
    if final.get("integrity", {}).get("sample_replay_complete") is not True:
        raise V3ReplayError("CAPTURE_INCOMPLETE: sampled decision boundaries are incomplete")
    config = _decode_production_value(configuration["motion_core"], CoreConfig, "configuration.motion_core")
    source_hash = authority_sha256 or reader.sha256()
    expected_digest, first_digest, second_digest = (hashlib.sha256() for _ in range(3))
    first_sink, second_sink = _OfflineFinalSink(), _OfflineFinalSink()
    first_core, second_core = MotionCore(first_sink, config), MotionCore(second_sink, config)
    first_tick = last_tick = None
    selected_count = 0
    repeated = True
    divergence = None
    selected_layers = tuple(layer for layer in CORE_LAYER_ORDER
        if int(window.start_layer[1:]) <= int(layer[1:]) <= int(window.end_layer[1:]))
    if not selected_layers:
        raise V3ReplayError("requested layer scope contains no Motion Core stages")
    try:
        for message, row in reader.iter_json_messages(topics=(TICK_TOPIC,),
                start_ns=window.requested_start_ns, end_ns=window.requested_end_ns):
            if len(message.data) > 16 * 1024 * 1024:
                raise V3ReplayError("sampled decision exceeds bounded record size")
            if not isinstance(row, Mapping):
                raise V3ReplayError("sampled decision row must be an object")
            tick, stamp = row.get("tick_id"), row.get("monotonic_ns")
            if type(tick) is not int or type(stamp) is not int or not _includes(tick, stamp, window):
                continue
            sample = row.get("sample_replay")
            if not isinstance(sample, Mapping) or sample.get("__type__") != "DecisionReplaySample":
                raise V3ReplayError("CAPTURE_INCOMPLETE: sample lacks closed replay boundary")
            inputs = _decode_production_value(sample.get("inputs"), TickInputs, "sample.inputs")
            before = _decode_production_value(sample.get("state_before"), CoreStateCheckpoint, "sample.state_before")
            expected = _decode_production_value(sample.get("expected"), TickResult, "sample.expected")
            context = inputs.context
            previous = before.engine_last_context
            if (context.tick_id != tick or context.monotonic_ns != stamp
                    or message.log_time_ns != stamp
                    or expected.trace.context != context or expected.final_actuation.context != context
                    or (previous is None and tick != 0)
                    or (previous is not None and (previous.tick_id != tick - 1
                        or previous.monotonic_ns >= stamp))):
                raise V3ReplayError("sample is not aligned to its original immediately preceding core state")
            first_core.restore(before)
            second_core.restore(before)
            first = first_core.run_tick(inputs)
            second = second_core.run_tick(inputs)
            same = (first == second and first_sink.last == second_sink.last
                and first_core.checkpoint() == second_core.checkpoint())
            repeated = repeated and same
            # Compare the selected completed stages, plus trace/final identity.
            # Original outputs are comparison values only, never replay inputs.
            def comparison(result):
                return {"context": result.trace.context, "fault_layer": result.trace.fault_layer,
                    "stage_order": result.trace.stage_order,
                    "layers": tuple(item for item in result.trace.layers if item.layer in selected_layers),
                    **({"final_actuation": result.final_actuation} if "L12" in selected_layers else {})}
            expected_value, first_value, second_value = map(comparison, (expected, first, second))
            _update_digest(expected_digest, expected_value)
            _update_digest(first_digest, first_value)
            _update_digest(second_digest, second_value)
            if divergence is None:
                difference = _first_value_difference(encode_value(expected_value), encode_value(first_value))
                if difference is not None:
                    field, wanted, actual = difference
                    divergence = {"tick_id": tick, "layer": "MotionCore", "field_path": field,
                        "reason": "RECORDED_DECISION_MISMATCH", "expected": wanted, "actual": actual}
                elif not same:
                    divergence = {"tick_id": tick, "layer": "MotionCore", "reason": "REPEATED_REPLAY_MISMATCH"}
            selected_count += 1
            first_tick = tick if first_tick is None else first_tick
            last_tick = tick
    finally:
        first_core.close()
        second_core.close()
    if not selected_count:
        raise V3ReplayError("requested replay selection contains no samples")
    if verify_authority_unchanged and reader.sha256() != source_hash:
        raise V3ReplayError("authority MCAP changed during sampled replay")
    result = {
        "schema": SAMPLED_REPLAY_SCHEMA,
        "status": "MATCH" if divergence is None and repeated else "MISMATCH",
        "physical_output": False,
        "continuous_state_comparison": False,
        "verification_scope": SAMPLED_REPLAY_SCOPE,
        "capture": {"path": str(reader.path.resolve()), "sha256": source_hash,
            "capture_id": runtime.get("capture_id"), "schema": "R2B4_MCAP_CAPTURE_V1",
            "tick_count": final.get("captured_tick_count")},
        "scope": {"requested": {"start_tick_id": window.requested_start_tick_id,
            "end_tick_id": window.requested_end_tick_id, "start_monotonic_ns": window.requested_start_ns,
            "end_monotonic_ns": window.requested_end_ns, "start_layer": window.start_layer,
            "end_layer": window.end_layer},
            "resolved": {"first_tick_id": first_tick, "last_tick_id": last_tick,
                "tick_count": selected_count, "layers": list(selected_layers)},
            "semantics": SAMPLED_REPLAY_SCOPE, "omitted_ticks_reconstructed": False},
        "reconstruction_contract": {"inputs": "ORIGINAL_CLOSED_CORE_INPUTS",
            "checkpoint": "ORIGINAL_STATE_IMMEDIATELY_BEFORE_EACH_SAMPLE",
            "configuration": "CAPTURED_TYPED_CORE_CONFIG", "production": "MOTION_CORE",
            "external_io": "NONE", "original_outputs_used_as_inputs": False},
        "determinism": {"selected_tick_count": selected_count, "restored_checkpoint_count": selected_count,
            "repeated_trace_match": repeated, "offline_write_count_first": first_sink.count,
            "offline_write_count_second": second_sink.count,
            "expected_trace_sha256": expected_digest.hexdigest(),
            "first_trace_sha256": first_digest.hexdigest(), "second_trace_sha256": second_digest.hexdigest()},
        "first_divergence": divergence,
        "source_first": _source_first_evidence(Path(project_root or Path.cwd()).resolve(),
            capture_source_manifest_path),
    }
    result["result_sha256"] = _payload_sha256(result)
    return result


def verify_sampled_result(path, result):
    """Check the result's closed scope and original immutable MCAP binding."""
    from .mcap_reader import McapReader, McapReadError
    from .replay import _payload_sha256, V3ReplayError
    unsigned = dict(result)
    unsigned.pop("result_sha256", None)
    checksum_ok = result.get("result_sha256") == _payload_sha256(unsigned)
    reason = None
    try:
        proof = result.get("determinism", {})
        count = proof.get("selected_tick_count")
        hashes = [proof.get(name) for name in ("expected_trace_sha256", "first_trace_sha256", "second_trace_sha256")]
        if (not checksum_ok or result.get("status") != "MATCH" or result.get("first_divergence") is not None
                or result.get("physical_output") is not False or result.get("continuous_state_comparison") is not False
                or result.get("verification_scope") != SAMPLED_REPLAY_SCOPE
                or type(count) is not int or count < 1 or proof.get("restored_checkpoint_count") != count
                or proof.get("repeated_trace_match") is not True
                or proof.get("offline_write_count_first") != count or proof.get("offline_write_count_second") != count
                or not all(isinstance(value, str) and len(value) == 64 for value in hashes)
                or len(set(hashes)) != 1
                or result.get("reconstruction_contract", {}).get("external_io") != "NONE"
                or result.get("reconstruction_contract", {}).get("original_outputs_used_as_inputs") is not False):
            raise V3ReplayError("invalid sampled decision replay result")
        reader = McapReader(result["capture"]["path"])
        if not reader.inspect(verify_chunks=True).valid:
            raise V3ReplayError("sampled replay source CRC preflight failed")
        final = reader.capture_integrity(require_raw_evidence=False)
        if reader.sha256() != result["capture"]["sha256"] or final["integrity"].get("sample_replay_complete") is not True:
            raise V3ReplayError("sampled replay source binding or coverage mismatch")
        # Verification reruns the same canonical sampled path, rather than
        # accepting self-consistent invented digest/scope fields in a result.
        from .mcap_replay_bridge import ReplayWindow
        request = result["scope"]["requested"]
        window = ReplayWindow(requested_start_tick_id=request.get("start_tick_id"),
            requested_end_tick_id=request.get("end_tick_id"), requested_start_ns=request.get("start_monotonic_ns"),
            requested_end_ns=request.get("end_monotonic_ns"), start_layer=request["start_layer"], end_layer=request["end_layer"])
        actual = replay_sampled_mcap(reader, final, window=window)
        for key in ("status", "capture", "scope", "determinism", "reconstruction_contract", "first_divergence"):
            if actual[key] != result[key]:
                raise V3ReplayError("sampled replay result differs from the original source: " + key)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as exc:
        reason = str(exc)
    return {"status": "PASS" if reason is None else "FAIL", "result_path": str(path.resolve()),
        "result_schema": result.get("schema"), "replay_status": result.get("status"), "checksum_ok": checksum_ok,
        "repeated_trace_match": reason is None, "first_divergence": result.get("first_divergence"),
        "continuous_state_comparison": False, "scope": SAMPLED_REPLAY_SCOPE, "reason": reason}
