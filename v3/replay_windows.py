"""Verification of independent canonical replay windows, never a new replayer."""
from pathlib import Path


def verify_windows_result(path, result):
    from .mcap_reader import TICK_TOPIC
    from .mcap_replay_bridge import ReplayBatch
    from .replay import (_payload_sha256, _regular_file, _json_object,
                         _verify_native_result, V3ReplayError, _LAYER_ORDER)

    unsigned = dict(result)
    unsigned.pop("result_sha256", None)
    checksum_ok = isinstance(result.get("result_sha256"), str) and result["result_sha256"] == _payload_sha256(unsigned)
    checked = 0
    reason = None
    try:
        windows = result.get("windows")
        if (not checksum_ok or result.get("status") != "MATCH"
                or result.get("continuous_state_comparison") is not False
                or result.get("physical_output") is not False
                or type(result.get("selected_tick_count")) is not int
                or result.get("scope") != "all decision ticks, independent canonical checkpoint slices"
                or not isinstance(windows, list) or not 1 <= len(windows) <= 10_000
                or path.stat().st_size > 8 * 1024 * 1024):
            raise V3ReplayError("invalid independent replay-window manifest")
        capture = result.get("capture")
        if not isinstance(capture, str):
            raise V3ReplayError("window manifest requires the original MCAP")
        with ReplayBatch(capture) as proof:
            if proof.authority_sha256 != result.get("source_sha256"):
                raise V3ReplayError("window source hash mismatch")
            first = last = None
            source_count = 0
            for message in proof.reader.iter_messages(topics=(TICK_TOPIC,)):
                if last is not None and message.sequence != last + 1:
                    raise V3ReplayError("window source tick sequence gap")
                first = message.sequence if first is None else first
                last = message.sequence
                source_count += 1
            actual_scope = dict(first_tick_id=first, last_tick_id=last, tick_count=source_count)
            declared_scope = result.get("source_scope")
            if (not isinstance(declared_scope, dict)
                    or any(type(declared_scope.get(key)) is not int for key in actual_scope)
                    or source_count < 1 or actual_scope != declared_scope
                    or source_count != proof.final_event["captured_tick_count"]):
                raise V3ReplayError("window source scope mismatch")
            expected_next, total, seen = first, 0, set()
            for window in windows:
                if not isinstance(window, dict):
                    raise V3ReplayError("invalid replay window")
                start, end, count = (window.get(key) for key in ("start_tick_id", "end_tick_id", "tick_count"))
                if (any(type(value) is not int for value in (start, end, count))
                        or start != expected_next or count < 1 or end - start + 1 != count
                        or window.get("status") != "MATCH"):
                    raise V3ReplayError("replay windows have a gap, overlap or failed scope")
                name = window.get("result")
                if (not isinstance(name, str) or Path(name).name != name or name in {".", ".."}
                        or name in seen):
                    raise V3ReplayError("invalid or duplicate window result path")
                child = _regular_file(path.parent / name, "window result")
                if child.resolve().parent != path.parent.resolve() or child.stat().st_size > 256 * 1024 * 1024:
                    raise V3ReplayError("window result is outside its bounded artifact directory")
                seen.add(name)
                value = _json_object(child, "window result")
                verification = _verify_native_result(child, value)
                scope = value.get("scope", {}).get("resolved", {})
                if (verification["status"] != "PASS" or window.get("result_sha256") != value.get("result_sha256")
                        or value.get("capture", {}).get("sha256") != proof.authority_sha256
                        or scope.get("first_tick_id") != start or scope.get("last_tick_id") != end
                        or scope.get("tick_count") != count or scope.get("layers") != list(_LAYER_ORDER)
                        or any(type(scope.get(key)) is not int for key in ("first_tick_id", "last_tick_id", "tick_count"))
                        or type(value.get("determinism", {}).get("selected_tick_count")) is not int
                        or value.get("determinism", {}).get("selected_tick_count") != count
                        or value.get("reconstruction_contract", {}).get("external_io") != "NONE"):
                    raise V3ReplayError("window child integrity, source or coverage mismatch")
                checked += 1
                expected_next, total = end + 1, total + count
                # Drop the full child trace before loading the next one.
                del value
            if total != source_count or total != result.get("selected_tick_count") or expected_next != last + 1:
                raise V3ReplayError("replay windows do not cover the complete source")
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, AttributeError) as exc:
        reason = str(exc)
    return {"status": "PASS" if reason is None else "FAIL", "result_path": str(path.resolve()),
            "result_schema": result.get("schema"), "replay_status": result.get("status"),
            "checksum_ok": checksum_ok, "repeated_trace_match": reason is None,
            "first_divergence": None, "continuous_state_comparison": False,
            "scope": result.get("scope"), "checked_window_count": checked,
            "source_sha256": result.get("source_sha256"), "reason": reason}
