"""Loaded source identity for the public service's inactive restart boundary."""
from __future__ import annotations

import hashlib
from pathlib import Path
import sys
import threading


LOADED_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
RESTART_EXIT = 75
RESTARTING = "PUBLIC_HOST_RESTARTING"


class LoadedSources:
    """Keep the loaded baseline; observing an edit never accepts it as loaded."""

    def __init__(self, root):
        self.root = Path(root).resolve()
        self._loaded = {}
        self._lock = threading.Lock()
        self._discover()
        catalog = self.root / "robot_skills" / "basic.json"
        if catalog.exists():
            self._loaded[catalog] = self._digest(catalog)

    @staticmethod
    def _digest(path):
        try:
            return hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError:
            return None

    def _discover(self):
        for module in tuple(sys.modules.values()):
            filename = getattr(module, "__file__", None)
            if not filename:
                continue
            path = Path(filename).resolve()
            if path.suffix != ".py" or not path.is_relative_to(self.root) or path in self._loaded:
                continue
            package = path.relative_to(self.root).parts[0]
            if not (package.startswith("r2b4_") or package in {"v3", "tools"}):
                continue
            self._loaded[path] = (getattr(module, "LIFE_SOURCE_HASH", None)
                or getattr(module, "LOADED_SOURCE_HASH", None) or self._digest(path))

    def changed(self):
        with self._lock:
            self._discover()
            return [str(path.relative_to(self.root)) for path, digest in self._loaded.items()
                    if self._digest(path) != digest]
