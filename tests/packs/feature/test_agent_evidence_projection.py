"""Bounded evidence keeps exact selected values, source identity and raw paging."""
import base64
import hashlib
import json
from contextlib import nullcontext
from types import SimpleNamespace

from r2b4_orchestration.agent_evidence_tools import build_evidence_tools
from tools.mcap.query import query
from tools.mcap.reader import Capture
from v3.mcap_writer import StdlibMcapWriter


def api(root):
    return {spec.name: handler for spec, handler in build_evidence_tools(root)}


def write_capture(path, rows):
    with path.open("wb") as stream:
        writer = StdlibMcapWriter(stream)
        writer.start()
        channel = writer.register_channel("/r2b4/tick")
        for tick, payload in enumerate(rows):
            writer.add_message(channel, log_time_ns=tick + 1, data=json.dumps(payload).encode(), sequence=tick)
        writer.finish()


def test_agent_field_projection_and_raw_pages_preserve_original_bytes(tmp_path):
    path = tmp_path / "source.mcap"
    payload = {"tick_id": 1, "points": [[i, i * .01, i % 255] for i in range(1024)]}
    write_capture(path, [payload])
    tools = api(tmp_path)
    projected = tools["mcap.query"]({"evidence": str(path), "field": "/points/999/2"})
    row = projected["rows"][0]
    assert row["selected_fields"] == {"/points/999/2": 234}
    assert "payload" not in row and "payload_base64" not in row
    assert len(json.dumps(projected)) < 2_000
    # Canonical query stays lossless by default: field is still only a filter.
    canonical = next(query(Capture.open(path), field="/points/999/2"))
    assert canonical["payload"] == payload
    collected = bytearray()
    offset = 0
    while offset is not None:
        page = tools["mcap.source_message"]({"evidence": str(path), "message_id": row["message_id"],
            "include_raw": True, "raw_offset": offset, "raw_limit_bytes": 1000})
        assert len(json.dumps(page, separators=(",", ":"))) <= 32_000
        collected.extend(base64.b64decode(page["payload_base64"]))
        offset = page["raw_range"]["next_offset_bytes"]
    assert hashlib.sha256(collected).hexdigest() == row["payload_sha256"]
    assert bytes(collected) == base64.b64decode(canonical["payload_base64"])


def test_many_large_messages_have_a_resumable_bounded_answer(tmp_path):
    path = tmp_path / "source.mcap"
    write_capture(path, [{"tick_id": i, "large": "x" * 40_000} for i in range(30)])
    first = api(tmp_path)["mcap.query"]({"evidence": str(path), "limit": 2})
    assert first["count"] == 2 and first["truncated"]
    assert len(json.dumps(first, separators=(",", ":"))) <= 32_000
    assert first["rows"][0]["details_omitted"]
    second = api(tmp_path)["mcap.query"]({"evidence": str(path), "limit": 2,
        "after_message_id": first["rows"][-1]["message_id"]})
    assert second["rows"][0]["message_id"] == first["next_message_id"]
    assert {row["message_id"] for row in first["rows"]}.isdisjoint(row["message_id"] for row in second["rows"])


def test_diag_projects_detail_but_persists_the_complete_report(tmp_path, monkeypatch):
    import tools.diag.context
    import tools.diag.registry
    import v3.host_cli
    full = {"schema": "R2B4_DIAG_RESULT_V3", "purpose": "DIAGNOSTIC_DATA_ONLY", "source": "MCAP_EVIDENCE_ONLY",
        "analyzer_id": "test", "admission": {"state": "INSUFFICIENT_EVIDENCE", "reasons": ["missing input"]},
        "root_cause_inferred": False, "evidence": {"path": "source.mcap", "source_sha256": "a" * 64},
        "producer": {"git_commit": "fixture"}, "contract": {}, "coverage": {}, "summary": {},
        "metrics": {"profiles": {"huge": "x" * 100_000}, "target": 234}, "observations": [], "episodes": []}
    registry = SimpleNamespace(ids=lambda: ("test",), run=lambda *args: SimpleNamespace(as_dict=lambda: full))
    monkeypatch.setattr(v3.host_cli, "hardware_guard", lambda root: nullcontext())
    monkeypatch.setattr(tools.diag.context, "open_context", lambda *args: SimpleNamespace(bundle=SimpleNamespace(root=tmp_path / "source.mcap")))
    monkeypatch.setattr(tools.diag.registry, "build_default_registry", lambda: registry)
    result = api(tmp_path)["diag.run"]({"analyzer": "test"})
    assert len(json.dumps(result, separators=(",", ":"))) <= 32_000
    assert result["admission"] == full["admission"] and result["root_cause_inferred"] is False
    from pathlib import Path
    raw = Path(result["artifact"]["path"]).read_bytes()
    assert json.loads(raw) == full and hashlib.sha256(raw).hexdigest() == result["artifact"]["sha256"]
    selected = api(tmp_path)["diag.run"]({"analyzer": "test", "select_fields": ["/metrics/target"]})
    assert selected["selected_fields"] == {"/metrics/target": 234}
