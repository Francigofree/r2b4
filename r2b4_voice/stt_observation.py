"""Bounded passive STT journal: disk stalls cannot hold up audio or cleanup."""

from __future__ import annotations

import queue
import threading
from pathlib import Path


class SttEventObserver:
    def __init__(self, journal):
        self._journal = journal
        self._queue = queue.Queue(maxsize=64)
        self.events_dropped = 0
        threading.Thread(target=self._run, name="r2b4-stt-journal", daemon=True).start()

    def __call__(self, event: str, details: dict) -> None:
        try:
            self._queue.put_nowait((event, {**details, "events_dropped": self.events_dropped}))
        except queue.Full:
            self.events_dropped += 1

    def _run(self):
        while True:
            event, details = self._queue.get()
            try:
                self._journal.append(event, **details)
            except Exception:
                self.events_dropped += 1
            finally:
                self._queue.task_done()


_observer = None
_lock = threading.Lock()


def observe_stt(event: str, details: dict) -> None:
    global _observer
    with _lock:
        if _observer is None:
            from v3.hri_evidence import HriEventJournal
            path = Path(__file__).resolve().parents[1] / "runtime" / "hri_events.ndjson"
            _observer = SttEventObserver(HriEventJournal(path))
    _observer(event, details)
