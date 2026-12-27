"""One Groq STT admission gate, including cooldown across service restarts."""

from __future__ import annotations

import json
import math
import os
import threading
import time
from datetime import timezone
from email.utils import parsedate_to_datetime
from pathlib import Path


def retry_after_seconds(value: str | None, *, wall_time=time.time) -> float:
    try:
        seconds = float(value)
    except (TypeError, ValueError):
        try:
            date = parsedate_to_datetime(value)
            if date.tzinfo is None:
                date = date.replace(tzinfo=timezone.utc)
            seconds = date.timestamp() - wall_time()
        except (TypeError, ValueError, OverflowError):
            return 60.0
    return max(0.0, seconds) if math.isfinite(seconds) and seconds >= 0 else 60.0


class SttAdmissionBlocked(RuntimeError):
    def __init__(self, reason: str, remaining_s: float = 0.0):
        self.reason = reason
        self.remaining_s = remaining_s
        super().__init__(f"Groq STT {reason}; retry in {remaining_s:.3f}s")


class SttRequestGate:
    def __init__(self, path: Path | None = None, *, monotonic=time.monotonic, wall_time=time.time):
        self._path = path
        self._monotonic = monotonic
        self._wall_time = wall_time
        self._until = 0.0
        self._busy = False
        self._lock = threading.Lock()
        try:
            self._boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        except OSError:
            self._boot_id = None

    def _restore(self) -> None:
        if self._path is None:
            return
        try:
            with self._path.open() as stream:
                state = json.loads(stream.read(4096))
            if self._boot_id and state.get("boot_id") == self._boot_id:
                until = float(state["until_monotonic"])
            else:
                until = self._monotonic() + max(0.0, float(state["until_wall"]) - self._wall_time())
            if math.isfinite(until):
                self._until = max(self._until, until)
        except (OSError, ValueError, TypeError, KeyError, AttributeError):
            pass

    def admit(self) -> None:
        with self._lock:
            self._restore()
            remaining = self._until - self._monotonic()
            if remaining > 0:
                raise SttAdmissionBlocked("RATE_LIMIT_COOLDOWN", remaining)
            if self._busy:
                raise SttAdmissionBlocked("REQUEST_IN_FLIGHT")
            self._busy = True

    def retry_after(self, value: str | None) -> float:
        return retry_after_seconds(value, wall_time=self._wall_time)

    def finish(self, *, cooldown_s: float | None = None) -> None:
        with self._lock:
            try:
                if cooldown_s is None:
                    return
                self._until = max(self._until, self._monotonic() + cooldown_s)
                if self._path is not None:
                    self._path.parent.mkdir(parents=True, exist_ok=True)
                    payload = {
                        "boot_id": self._boot_id,
                        "until_monotonic": self._until,
                        "until_wall": self._wall_time() + max(0.0, self._until - self._monotonic()),
                    }
                    temporary = self._path.with_name(self._path.name + f".{os.getpid()}.pending")
                    fd = os.open(temporary, os.O_CREAT | os.O_TRUNC | os.O_WRONLY, 0o600)
                    with os.fdopen(fd, "w") as stream:
                        json.dump(payload, stream)
                    os.replace(temporary, self._path)
            except OSError:
                # The in-memory cooldown remains in force if persistence fails.
                pass
            finally:
                self._busy = False


GROQ_STT_GATE = SttRequestGate(Path(__file__).resolve().parents[1] / "runtime" / "groq_stt_cooldown.json")
