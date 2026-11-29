"""Independent checkpoint windows retain source, coverage and child integrity."""
from copy import deepcopy
import json

import pytest

from test_agent_evidence_feedback import _native_capture
from rig import ROOT
from tools.navigation_simulator.evidence import _replay_windows
from v3.mcap_replay_bridge import ReplayBatch, ReplayWindow, McapReplayBridgeError
from v3.replay import _payload_sha256, verify_replay_result, write_replay_result


def signed(value):
    value = deepcopy(value)
    value.pop("result_sha256", None)
    value["result_sha256"] = _payload_sha256(value)
    return value


def test_window_batch_reuses_preflight_and_feedback_preserves_its_scope(tmp_path, monkeypatch):
    from v3.mcap_reader import McapReader
    from r2b4_orchestration.agent_evidence_tools import _feedback_replay
    capture = _native_capture(tmp_path / "source.mcap").path
    calls = {"inspect": 0, "capture_integrity": 0, "sha256": 0}
    for name in calls:
        original = getattr(McapReader, name)
        def counted(self, *args, _name=name, _original=original, **kwargs):
            calls[_name] += 1
            return _original(self, *args, **kwargs)
        monkeypatch.setattr(McapReader, name, counted)
    output = tmp_path / "windows.json"
    aggregate = _replay_windows(capture, ROOT, output, window_ticks=2)
    assert aggregate["status"] == "MATCH" and len(aggregate["windows"]) == 2
    assert calls == {"inspect": 1, "capture_integrity": 1, "sha256": 2}
    write_replay_result(aggregate, output)
    verified = verify_replay_result(output)
    assert verified["status"] == "PASS" and verified["checked_window_count"] == 2
    assert verified["continuous_state_comparison"] is False
    feedback = _feedback_replay(ROOT, output, aggregate["source_sha256"])
    assert feedback["verified_match"] is True and feedback["continuous_state_comparison"] is False
    assert feedback["repeated_trace_match"] is None
    assert "independent" in feedback["verification_scope"]


def test_window_manifest_rejects_tampered_missing_and_rebound_children(tmp_path):
    capture = _native_capture(tmp_path / "source.mcap").path
    output = tmp_path / "windows.json"
    aggregate = _replay_windows(capture, ROOT, output, window_ticks=2)
    originals = {row["result"]: (tmp_path / row["result"]).read_bytes() for row in aggregate["windows"]}
    for mutation in ("checksum", "missing", "child_checksum", "other_capture", "child_scope",
                     "gap", "duplicate", "escape", "symlink", "omitted_tail"):
        for name, raw in originals.items():
            child_path = tmp_path / name
            if child_path.is_symlink():
                child_path.unlink()
            child_path.write_bytes(raw)
        changed = deepcopy(aggregate)
        first = changed["windows"][0]
        child_path = tmp_path / first["result"]
        if mutation == "checksum":
            changed["selected_tick_count"] = 99
        elif mutation == "missing":
            child_path.unlink()
        elif mutation == "child_checksum":
            child_path.write_text(child_path.read_text().replace('"MATCH"', '"OTHER"', 1))
        elif mutation in {"other_capture", "child_scope"}:
            child = json.loads(child_path.read_text())
            if mutation == "other_capture":
                child["capture"]["sha256"] = "f" * 64
            else:
                child["scope"]["resolved"]["tick_count"] = 1
            child = signed(child)
            write_replay_result(child, child_path)
            first["result_sha256"] = child["result_sha256"]
        elif mutation == "gap":
            changed["windows"][1]["start_tick_id"] += 1
        elif mutation == "duplicate":
            changed["windows"][1]["result"] = first["result"]
        elif mutation == "escape":
            first["result"] = "../outside.json"
        elif mutation == "symlink":
            outside = tmp_path / "other.json"
            outside.write_bytes(child_path.read_bytes())
            child_path.unlink()
            child_path.symlink_to(outside)
        elif mutation == "omitted_tail":
            changed["windows"].pop()
            changed["selected_tick_count"] = 2
            changed["source_scope"].update(last_tick_id=1, tick_count=2)
        write_replay_result(changed if mutation == "checksum" else signed(changed), output)
        assert verify_replay_result(output)["status"] == "FAIL", mutation


def test_batch_rejects_source_changes_before_another_window(tmp_path):
    capture = _native_capture(tmp_path / "source.mcap").path
    with pytest.raises(McapReplayBridgeError, match="changed"):
        with ReplayBatch(capture, project_root=ROOT) as batch:
            assert batch.run(ReplayWindow(requested_end_tick_id=0))["status"] == "MATCH"
            with capture.open("ab") as stream:
                stream.write(b"changed after first window")
            batch.run(ReplayWindow(requested_start_tick_id=1))
