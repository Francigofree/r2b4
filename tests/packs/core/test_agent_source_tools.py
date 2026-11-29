"""Production source coverage and bounded, resumable reads without path escapes."""
from pathlib import Path

import pytest

from r2b4_orchestration.agent_source_tools import build_source_tools


def tools(root):
    return {spec.name: handler for spec, handler in build_source_tools(root)}


def put(root, name, text):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


def test_production_languages_scoped_search_and_history_are_distinct(tmp_path):
    api = tools(tmp_path)
    for name in ("deploy/controller.cpp", "deploy/wheel.hpp", "conf/nav.yaml", "conf/tree.xml",
                 ".github/workflows/gate.yml", "deploy/CMakeLists.txt"):
        put(tmp_path, name, "production needle\n")
        assert "production needle" in api["source.read"]({"path": name})["content"]
    put(tmp_path, "docs/current.md", "current needle\n")
    put(tmp_path, "docs/history/old.md", "historical needle\n")
    assert len(api["source.search"]({"query": "needle", "path": "conf"})["hits"]) == 2
    assert len(api["source.search"]({"query": "needle", "path": "deploy/controller.cpp"})["hits"]) == 1
    current = api["docs.search"]({"query": "needle"})
    assert [hit["path"] for hit in current["hits"]] == ["docs/current.md"]
    history = api["docs.search"]({"query": "needle", "include_history": True})
    assert {hit["document_status"] for hit in history["hits"]} == {"CURRENT", "HISTORICAL"}
    assert api["docs.read"]({"path": "docs/history/old.md"})["document_status"] == "HISTORICAL"


def test_search_prunes_temporary_hidden_and_linked_trees(tmp_path, monkeypatch):
    import r2b4_orchestration.agent_source_tools as source
    for name in ("runtime/a.yaml", "tmp/a.cpp", "replayer_data/a.py", ".private/a.py", "secrets/key.yaml"):
        put(tmp_path, name, "hidden needle")
    put(tmp_path, "source/visible.py", "visible needle\n")
    (tmp_path / "alias").symlink_to(tmp_path / "source", target_is_directory=True)
    walked = []
    real_walk = source.os.walk
    def walk(*args, **kwargs):
        for entry in real_walk(*args, **kwargs):
            walked.append(Path(entry[0]).relative_to(tmp_path).as_posix())
            yield entry
    monkeypatch.setattr(source.os, "walk", walk)
    api = tools(tmp_path)
    result = api["source.search"]({"query": "needle"})
    assert [hit["path"] for hit in result["hits"]] == ["source/visible.py"]
    assert set(walked) == {".", "source"}
    for path in ("runtime/a.yaml", "tmp/a.cpp", "alias/visible.py", ".private/a.py", "../outside.py"):
        with pytest.raises(ValueError):
            api["source.read"]({"path": path})
        with pytest.raises(ValueError):
            api["source.search"]({"query": "needle", "path": path})


def test_large_line_is_bounded_and_exactly_resumable(tmp_path):
    original = "a" * 20_000 + "needle" + "b" * 300
    put(tmp_path, "giant.cpp", original + "\nlast\n")
    api = tools(tmp_path)
    first = api["source.read"]({"path": "giant.cpp", "end_line": 1})
    assert len(first["content"]) <= 16_000 and first["truncated"]
    second = api["source.read"]({"path": "giant.cpp", "start_line": first["next_line"],
        "start_column": first["next_column"], "end_line": 1})
    assert first["content"].split(": ", 1)[1] + second["content"].split(": ", 1)[1] == original
    assert (second["next_line"], second["next_column"]) == (2, 1)
    last = api["source.read"]({"path": "giant.cpp", "start_line": 2})
    assert last["content"] == "2: last" and not last["truncated"]
    assert "needle" in api["source.search"]({"query": "needle"})["hits"][0]["text"]


@pytest.mark.parametrize("newline", ["", "\n"])
def test_exact_character_boundary_does_not_invent_omission(tmp_path, newline):
    put(tmp_path, "exact.py", "a" * (16_000 - len("1: ")) + newline)
    result = tools(tmp_path)["source.read"]({"path": "exact.py"})
    assert len(result["content"]) == 16_000 and not result["truncated"]
