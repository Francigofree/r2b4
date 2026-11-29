"""Bounded read-only source/document/config tools for AgentCore."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
from collections.abc import Mapping

from .agent_contracts import AgentToolSpec

_DENY_PARTS = frozenset({
    ".git", "runtime", ".upgrade_backups", "__pycache__", ".pytest_cache",
    ".mypy_cache", ".venv", "venv", "old", "tmp", "replayer_data", "secrets", "credentials",
})
_SOURCE_SUFFIXES = frozenset({".py", ".sh", ".c", ".cc", ".cpp", ".cxx", ".h", ".hpp", ".yaml", ".yml", ".xml"})
_DOC_SUFFIXES = frozenset({".md"})
_CONFIG_FILES = frozenset({"hardver.json", "fizika.json", "speed_map.json", "vezerles.json"})
_READ_CHAR_LIMIT = 16_000


def _repository_path(root: Path, raw: object) -> Path:
    if not isinstance(raw, str) or not raw.strip():
        raise ValueError("path must be non-empty text")
    relative = Path(raw.strip())
    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError("path is outside the readable R2B4 surface")
    for index, part in enumerate(relative.parts):
        if part in _DENY_PARTS or (part.startswith(".") and not (index == 0 and part == ".github")):
            raise ValueError("path is outside the readable R2B4 surface")
        if (root.joinpath(*relative.parts[:index + 1])).is_symlink():
            raise ValueError("symlink paths are not exposed to the LLM")
    path = root / relative
    if not path.resolve().is_relative_to(root) or path.stem in {"secrets", "credentials"}:
        raise ValueError("path is outside the readable R2B4 surface")
    return path


def _historical(root, path):
    relative = path.relative_to(root)
    return relative.parts[:2] in {("docs", "analysis"), ("docs", "history")}


def _args(value: Mapping[str, object], allowed: set[str]) -> dict[str, object]:
    raw = dict(value)
    unknown = sorted(set(raw) - allowed)
    if unknown:
        raise ValueError("unknown arguments: " + ", ".join(unknown))
    return raw


def _safe_relative(root: Path, raw: object, *, suffixes: frozenset[str], allow_root_r: bool = False) -> Path:
    path = _repository_path(root, raw)
    relative = path.relative_to(root)
    if not path.is_file():
        raise ValueError("path is not a regular repository file")
    if path.name.startswith("."):
        raise ValueError("hidden files are not exposed to the LLM")
    if path.suffix not in suffixes and not (allow_root_r and (relative == Path("r") or path.name == "CMakeLists.txt")):
        raise ValueError("file type is not exposed by this tool")
    return path


def _candidate_files(root: Path, suffixes: frozenset[str], *, allow_root_r: bool = False,
                     scope=None, include_history=True):
    start = _repository_path(root, "." if scope is None else scope)
    if not start.exists():
        raise ValueError("search path does not exist")
    def allowed(path):
        try:
            _repository_path(root, str(path.relative_to(root)))
            return include_history or not _historical(root, path)
        except ValueError:
            return False
    if not allowed(start):
        return
    if start.is_file():
        paths = ((start.parent, [], [start.name]),)
    else:
        paths = os.walk(start, topdown=True, followlinks=False)
    for directory, dirs, files in paths:
        parent = Path(directory)
        dirs[:] = sorted(name for name in dirs if allowed(parent / name))
        for name in sorted(files):
            path = parent / name
            if allowed(path) and path.is_file() and (path.suffix in suffixes
                    or allow_root_r and (path.relative_to(root) == Path("r") or path.name == "CMakeLists.txt")):
                yield path


def _search(root: Path, value: Mapping[str, object], *, docs: bool) -> object:
    args = _args(value, {"query", "limit", "path", "include_history"})
    include_history = args.get("include_history", False)
    if type(include_history) is not bool:
        raise ValueError("include_history must be boolean")
    query = args.get("query")
    if not isinstance(query, str) or not query.strip():
        raise ValueError("query must be non-empty text")
    query_cf = query.casefold()
    limit = args.get("limit", 20)
    if not isinstance(limit, int) or isinstance(limit, bool) or not 1 <= limit <= 50:
        raise ValueError("limit must be an integer within [1, 50]")
    suffixes = _DOC_SUFFIXES if docs else _SOURCE_SUFFIXES
    hits: list[dict[str, object]] = []
    skipped = {"too_large": 0, "unreadable": 0}
    def result(limit_reached):
        return {"query": query, "hits": hits, "truncated": limit_reached,
                "limit_reached": limit_reached, "history_excluded": docs and not include_history,
                "skipped_files": skipped}
    for path in _candidate_files(root, suffixes, allow_root_r=not docs,
                                 scope=args.get("path"), include_history=include_history if docs else True):
        try:
            if path.stat().st_size > 2_000_000:
                skipped["too_large"] += 1
                continue
            with path.open(encoding="utf-8") as stream:
                for number, line in enumerate(stream, 1):
                    position = line.casefold().find(query_cf)
                    if position < 0:
                        continue
                    if not line.isascii():
                        folded, folded_position = 0, position
                        for position, character in enumerate(line):
                            if folded >= folded_position:
                                break
                            folded += len(character.casefold())
                    # Include the match even when it occurs late in a long line.
                    start = max(0, position - 100)
                    snippet = line[start:start + 500].rstrip("\r\n")
                    hits.append({"path": str(path.relative_to(root)), "line": number,
                        "text": snippet, "column": start + 1,
                        "text_truncated": start > 0 or start + len(snippet) < len(line.rstrip("\r\n")),
                        "document_status": "HISTORICAL" if _historical(root, path) else "CURRENT"})
                    if len(hits) >= limit:
                        return result(True)
        except (OSError, UnicodeError):
            skipped["unreadable"] += 1
            continue
    return result(False)


def _read(root: Path, value: Mapping[str, object], *, docs: bool) -> object:
    args = _args(value, {"path", "start_line", "end_line", "start_column"})
    path = _safe_relative(
        root,
        args.get("path"),
        suffixes=_DOC_SUFFIXES if docs else _SOURCE_SUFFIXES,
        allow_root_r=not docs,
    )
    start = args.get("start_line", 1)
    end = args.get("end_line")
    if not isinstance(start, int) or isinstance(start, bool) or start < 1:
        raise ValueError("start_line must be a positive integer")
    if end is None:
        end = start + 199
    if not isinstance(end, int) or isinstance(end, bool) or end < start:
        raise ValueError("end_line must be >= start_line")
    if end - start + 1 > 240:
        raise ValueError("at most 240 lines may be read at once")
    column = args.get("start_column", 1)
    if type(column) is not int or column < 1:
        raise ValueError("start_column must be a positive 1-based column")
    selected, chars, next_line, next_column = [], 0, None, None
    with path.open(encoding="utf-8", newline=None) as stream:
        for _ in range(start - 1):
            while True:
                part = stream.readline(_READ_CHAR_LIMIT)
                if not part or part.endswith("\n"):
                    break
            if not part:
                break
        remaining_column = column - 1
        while remaining_column:
            part = stream.readline(min(remaining_column, _READ_CHAR_LIMIT))
            if not part or part.endswith("\n"):
                raise ValueError("start_column is beyond the selected line")
            remaining_column -= len(part)
        for number in range(start, end + 1):
            prefix = f"{number}: "
            available = _READ_CHAR_LIMIT - chars - len(prefix) - bool(selected)
            if available < 1:
                if stream.read(1):
                    next_line, next_column = number, column if number == start else 1
                break
            part = stream.readline(available + 2)
            if not part:
                break
            line = part.rstrip("\n")
            clipped = len(line) > available
            selected.append(prefix + line[:available])
            chars += len(selected[-1]) + (len(selected) > 1)
            if clipped:
                next_line, next_column = number, (column if number == start else 1) + available
                break
        else:
            if stream.read(1):
                next_line, next_column = end + 1, 1
    text = "\n".join(selected)
    return {
        "path": str(path.relative_to(root)),
        "start_line": start,
        "end_line": start + max(0, len(selected) - 1),
        "content": text,
        "start_column": column, "truncated": next_line is not None,
        "next_line": next_line, "next_column": next_column,
        "character_limit": _READ_CHAR_LIMIT,
        "document_status": "HISTORICAL" if _historical(root, path) else "CURRENT",
    }


def _config_read(root: Path, value: Mapping[str, object]) -> object:
    args = _args(value, {"config", "path"})
    name = args.get("config", "vezerles.json")
    if not isinstance(name, str) or name not in _CONFIG_FILES:
        raise ValueError("config must be one of the four production config files")
    path = _repository_path(root, "conf/" + name)
    if path.is_symlink() or not path.is_file():
        raise ValueError("production config is missing or unsafe")
    raw = path.read_bytes()
    document = json.loads(raw)
    dotted = args.get("path")
    value_out: object = document
    if dotted is not None:
        if not isinstance(dotted, str) or not dotted.strip():
            raise ValueError("path must be non-empty text")
        for part in dotted.split("."):
            if not isinstance(value_out, Mapping) or part not in value_out:
                raise KeyError(f"unknown config path: {dotted}")
            value_out = value_out[part]
    return {
        "config": name,
        "path": dotted,
        "value": value_out,
        "sha256": hashlib.sha256(raw).hexdigest(),
    }


def build_source_tools(project_root: Path):
    root = Path(project_root).resolve()
    return (
        (
            AgentToolSpec(
                "source.search",
                "Search current R2B4 Python/shell/C++ source, ROS YAML/XML and tests. Runtime, temporary, backup and secret trees are pruned; .github workflows are readable.",
                "READ",
                {"query": "required string", "limit": "optional integer 1..50", "path": "optional repository-relative file or directory scope"},
            ),
            lambda args: _search(root, args, docs=False),
        ),
        (
            AgentToolSpec(
                "source.read",
                "Read up to 240 lines / 16000 characters from Python/shell/C++/ROS source. Resume a truncated line at next_line/next_column.",
                "READ",
                {"path": "required repository-relative path", "start_line": "optional positive integer", "end_line": "optional integer; max 240 lines",
                 "start_column": "optional 1-based column on the first selected line, default 1"},
            ),
            lambda args: _read(root, args, docs=False),
        ),
        (
            AgentToolSpec(
                "docs.search",
                "Search current Markdown contracts/docs. Historical analysis/history is excluded unless include_history is true and is always labelled.",
                "READ",
                {"query": "required string", "limit": "optional integer 1..50", "path": "optional repository-relative file or directory scope",
                 "include_history": "optional boolean, default false"},
            ),
            lambda args: _search(root, args, docs=True),
        ),
        (
            AgentToolSpec(
                "docs.read",
                "Read a bounded line range from current R2B4 Markdown contracts/documentation.",
                "READ",
                {"path": "required repository-relative .md path", "start_line": "optional positive integer", "end_line": "optional integer; max 240 lines",
                 "start_column": "optional 1-based column on the first selected line, default 1"},
            ),
            lambda args: _read(root, args, docs=True),
        ),
        (
            AgentToolSpec(
                "config.read",
                "Read the active production JSON config or one dotted path. This tool never modifies config.",
                "READ",
                {"config": "optional hardver.json|fizika.json|speed_map.json|vezerles.json", "path": "optional dotted path"},
            ),
            lambda args: _config_read(root, args),
        ),
    )


__all__ = ["build_source_tools"]
