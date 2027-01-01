"""Ordinary Python skill files; discovery never executes their code."""

from __future__ import annotations

import ast
import codecs
from dataclasses import dataclass
import hashlib
import keyword
import json
import os
from pathlib import Path
import tempfile
import threading


MAX_SOURCE_BYTES = 262_144
MAX_DESCRIPTION_BYTES = 8192
_RESERVED_NAMES = {"list", "create", "run", "stop", "revoke", "status", "update", "source", "test", "describe", "copy", "__init__"}


@dataclass(frozen=True)
class SkillSource:
    name: str
    path: Path
    source: str
    source_hash: str
    descriptor: dict[str, object]


class SkillLibrary:
    """The working-tree .py file is the saved skill, without an activation step."""

    def __init__(self, root: Path | str = "robot_skills") -> None:
        self.root = Path(root).resolve()
        self._lock = threading.RLock()
        # Repository-owned catalogue, outside all runtime skill write APIs.
        # A development edit takes effect with a new library/host instance.
        catalog = self.root / "basic.json"
        if catalog.is_symlink():
            raise ValueError("basic skill catalogue must not be a symlink")
        self._basic = json.loads(self._read(catalog, 65_536)) if catalog.exists() else {}
        if not isinstance(self._basic, dict):
            raise ValueError("basic skill catalogue must be an object")
        for name, metadata in self._basic.items():
            self._path(name)
            if (not isinstance(metadata, dict) or set(metadata) - {
                    "category", "requires_motion", "capabilities", "summary", "result_description", "level", "uses", "task_recipe", "autonomy_program"}):
                raise ValueError("invalid basic skill metadata")
            if type(metadata.get("level", 0)) is not int or not 0 <= metadata.get("level", 0) <= 3:
                raise ValueError("skill level must be an integer in [0, 3]")
            if "autonomy_program" in metadata and (type(metadata["autonomy_program"]) is not bool or metadata.get("level") != 3):
                raise ValueError("autonomy_program requires a repository LVL3 skill")
            if "task_recipe" in metadata and (type(metadata["task_recipe"]) is not bool or metadata.get("level", 0) < 1):
                raise ValueError("task_recipe requires a repository skill at level 1..3")
            uses = metadata.get("uses", [])
            if not isinstance(uses, list) or any(not isinstance(child, str) for child in uses):
                raise ValueError("skill uses must be a list of skill names")
            if len(uses) != len(set(uses)) or any(child not in self._basic or
                    self._basic[child].get("level", 0) >= metadata.get("level", 0) for child in uses):
                raise ValueError("skill dependencies must exist at a lower level")

    def _catalog_metadata(self, name):
        protected = name in self._basic
        level = self._basic[name].get("level", 0) if protected else None
        return {**self._basic.get(name, {}), "level": level, "uses": list(self._basic.get(name, {}).get("uses", [])),
                "origin": ("basic" if level == 0 else "repository") if protected else "user",
                "read_only": protected}

    def _path(self, name: str) -> Path:
        if (not isinstance(name, str) or not name.isidentifier() or keyword.iskeyword(name)
                or name in _RESERVED_NAMES or len(name) > 128):
            raise ValueError("skill name must be an unreserved Python identifier")
        path = self.root / f"{name}.py"
        if path.is_symlink():
            raise ValueError("skill entry file must not be a symlink")
        return path

    @staticmethod
    def _parse(source: str, path: Path) -> ast.Module:
        if not isinstance(source, str) or len(source.encode("utf-8")) > MAX_SOURCE_BYTES:
            raise ValueError("skill source exceeded its bound")
        return ast.parse(source, filename=str(path))

    @staticmethod
    def _read(path: Path, limit: int) -> str:
        with path.open("rb") as handle:
            data = handle.read(limit + 1)
        if len(data) > limit:
            raise ValueError(f"skill file exceeded its bound: {path.name}")
        return data.decode("utf-8")

    @staticmethod
    def _description_prefix(text: str) -> tuple[str, bool]:
        data = text.encode("utf-8")
        truncated = len(data) > MAX_DESCRIPTION_BYTES
        decoder = codecs.getincrementaldecoder("utf-8")()
        return decoder.decode(data[:MAX_DESCRIPTION_BYTES], final=not truncated), truncated

    @classmethod
    def _read_description(cls, path: Path) -> tuple[str, bool]:
        # Fixed lookahead completes a UTF-8 character crossing the byte bound.
        # Strict decoding still rejects malformed bytes in the consumed prefix.
        with path.open("rb") as handle:
            data = handle.read(MAX_DESCRIPTION_BYTES + 4)
        decoder = codecs.getincrementaldecoder("utf-8")()
        text = decoder.decode(data, final=len(data) < MAX_DESCRIPTION_BYTES + 4)
        prefix, _ = cls._description_prefix(text)
        return prefix, len(data) > MAX_DESCRIPTION_BYTES

    @staticmethod
    def _describe(name: str, path: Path, tree: ast.Module, description: str,
                  source_hash: str, description_truncated: bool = False) -> dict[str, object]:
        entry = next((node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
                      and node.name == "run"), None)
        parameters: dict[str, object] = {}
        if entry is not None:
            positional = (*entry.args.posonlyargs, *entry.args.args)
            defaults = [None] * (len(positional) - len(entry.args.defaults)) + list(entry.args.defaults)
            for arg, default in (*zip(positional[1:], defaults[1:]),
                                 *zip(entry.args.kwonlyargs, entry.args.kw_defaults)):
                parameter: dict[str, object] = {"required": default is None}
                if arg.annotation is not None:
                    parameter["type"] = ast.unparse(arg.annotation)[:256]
                if default is not None:
                    # This is presentation, not evaluation of a Python default expression.
                    parameter["default"] = ast.unparse(default)[:256]
                    try:
                        literal = ast.literal_eval(default)
                        json.dumps(literal, allow_nan=False)
                        parameter["default_value"] = literal
                    except (ValueError, TypeError, SyntaxError):
                        pass
                parameters[arg.arg] = parameter
            if entry.args.kwarg is not None:
                parameters["**" + entry.args.kwarg.arg] = {"required": False}
        text = description or ast.get_docstring(tree) or (ast.get_docstring(entry) if entry else "") or ""
        text, text_truncated = SkillLibrary._description_prefix(text)
        result = ast.unparse(entry.returns)[:256] if entry and entry.returns else "Python return value"
        return {"name": name, "description": text,
                "description_truncated": description_truncated or text_truncated, "parameters": parameters,
                "result": result, "availability": {"supported": True, "available": True, "ready": True},
                "source_path": str(path), "source_hash": source_hash}

    def load(self, name: str) -> SkillSource:
        with self._lock:
            path = self._path(name)
            source = self._read(path, MAX_SOURCE_BYTES)
            description_path = path.with_suffix(".md")
            description, description_truncated = (self._read_description(description_path)
                                                  if description_path.exists() else ("", False))
            digest = hashlib.sha256(source.encode("utf-8")).hexdigest()
            try:
                tree = self._parse(source, path)
                descriptor = self._describe(name, path, tree, description, digest, description_truncated)
            except SyntaxError as exc:
                # Source retrieval must still work when an IDE edit needs repair.
                descriptor = {"name": name, "description": description, "parameters": {}, "result": None,
                              "description_truncated": description_truncated,
                              "source_path": str(path), "source_hash": digest,
                              "availability": {"supported": True, "available": True, "ready": False},
                              "error": f"{type(exc).__name__}:{exc}"[:1024]}
            test_path = self.root / "tests" / f"test_{name}.py"
            if test_path.is_file():
                descriptor["test_path"] = str(test_path)
                if not test_path.is_symlink():
                    try:
                        test_source = self._read(test_path, MAX_SOURCE_BYTES)
                        descriptor["test_source_hash"] = hashlib.sha256(test_source.encode("utf-8")).hexdigest()
                    except (OSError, ValueError, UnicodeError) as exc:
                        descriptor["test_error"] = f"{type(exc).__name__}:{exc}"[:1024]
            descriptor.update(self._catalog_metadata(name))
            return SkillSource(name, path, source, digest, descriptor)

    def list(self, search: str = "") -> list[dict[str, object]]:
        if not isinstance(search, str) or len(search) > 512:
            raise ValueError("skill search must be a bounded string")
        with self._lock:
            result = []
            names = {path.stem for path in self.root.glob("*.py")} | self._basic.keys()
            for name in sorted(names):
                if name in _RESERVED_NAMES:
                    continue
                try:
                    descriptor = self.load(name).descriptor
                except (OSError, ValueError, SyntaxError, UnicodeError) as exc:
                    # Editing a broken entry must not hide every other saved skill.
                    descriptor = {"name": name, "description": "", "parameters": {}, "result": None,
                                  "availability": {"supported": True, "available": False, "ready": False},
                                  **self._catalog_metadata(name),
                                  "error": f"{type(exc).__name__}:{exc}"[:1024]}
                if not search or search.casefold() in str(descriptor).casefold():
                    result.append(descriptor)
            return result

    @staticmethod
    def _write(path: Path, text: str, *, create: bool) -> None:
        """Atomic save; exclusive create cannot overwrite an existing working file."""
        fd, temporary = tempfile.mkstemp(prefix=f".{path.stem}-", dir=path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(text)
                handle.flush()
                os.fsync(handle.fileno())
            if create:
                os.link(temporary, path)
            else:
                os.chmod(temporary, path.stat().st_mode & 0o777)
                os.replace(temporary, path)
        finally:
            Path(temporary).unlink(missing_ok=True)

    def _save(self, name: str, source: str, description: str | None, test_source: str | None,
              *, create: bool) -> dict[str, object]:
        with self._lock:
            path = self._path(name)
            if name in self._basic:
                raise PermissionError("BASIC_SKILL_READ_ONLY:" + name)
            self._parse(source, path)
            if test_source is not None:
                self._parse(test_source, self.root / "tests" / f"test_{name}.py")
            if description is not None and (not isinstance(description, str)
                    or len(description.encode("utf-8")) > MAX_DESCRIPTION_BYTES):
                raise ValueError("skill description exceeded its bound")
            self.root.mkdir(parents=True, exist_ok=True)
            if not create and not path.exists():
                raise FileNotFoundError(path)
            self._write(path, source, create=create)
            if description is not None:
                description_path = path.with_suffix(".md")
                self._write(description_path, description, create=not description_path.exists())
            if test_source is not None:
                test_path = self.root / "tests" / f"test_{name}.py"
                test_path.parent.mkdir(exist_ok=True)
                self._write(test_path, test_source, create=not test_path.exists())
            return self.load(name).descriptor

    def create(self, name: str, source: str, description: str | None = None,
               test_source: str | None = None) -> dict[str, object]:
        return self._save(name, source, description, test_source, create=True)

    def update(self, name: str, source: str, description: str | None = None,
               test_source: str | None = None) -> dict[str, object]:
        return self._save(name, source, description, test_source, create=False)

    def copy(self, name: str, new_name: str) -> dict[str, object]:
        """An exclusive, editable source copy; it does not inherit basic status."""
        with self._lock:
            loaded = self.load(name)
            return self.create(new_name, loaded.source, loaded.descriptor["description"])


__all__ = ["SkillLibrary", "SkillSource"]
