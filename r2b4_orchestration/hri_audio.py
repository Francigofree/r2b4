"""Semantic skill audio facade; the voice service remains the device owner."""
from __future__ import annotations

import threading
import uuid

from r2b4_voice.skill_audio import audio_request


class HriAudioAdapter:
    capability_names = frozenset({"hri.state", "hri.speak", "hri.listen", "hri.ask", "hri.job", "hri.cancel"})

    def __init__(self, root):
        self.root = root
        self._lock = threading.Lock()
        self._pending = set()
        self._owners = {}
        self._wake = threading.Event()
        self._closed = False
        self._thread = None

    def state(self):
        try:
            return audio_request(self.root, "hri.state")
        except (OSError, RuntimeError, ValueError):
            return {"available": False, "reason": "HRI_VOICE_SERVICE_UNAVAILABLE"}

    def descriptors(self):
        state = self.state()
        available = state.get("available") is True
        params = {
            "hri.speak": {"text": {"type": "string", "required": True}, "timeout_s": {"type": "number"}},
            "hri.ask": {"text": {"type": "string", "required": True}, "timeout_s": {"type": "number"}},
            "hri.listen": {"timeout_s": {"type": "number"}},
            "hri.job": {"job_id": {"type": "string", "required": True}},
            "hri.cancel": {"job_id": {"type": "string", "required": True}},
        }
        descriptions = {
            "hri.state": "Read voice availability, microphone, providers and the live llm_enabled/wake_enabled policy.",
            "hri.speak": "Queue bounded speech on the shared voice owner; poll hri.job for PLAYED or failure.",
            "hri.listen": "Listen once without wake; text goes only to the requesting skill. Poll hri.job.",
            "hri.ask": "Speak a question then listen once atomically, within one total timeout; poll hri.job.",
            "hri.job": "Read an owned audio request: QUEUED/RUNNING/PLAYED/HEARD/TIMEOUT/CANCELLED/FAILED.",
            "hri.cancel": "Cancel only the caller's audio request; shared wake service remains running.",
        }
        return {name: {"name": name, "kind": "read" if name == "hri.state" else "action",
                "description": descriptions[name], "parameters": params.get(name, {}),
                "supported": True, "available": available if name != "hri.state" else True,
                "ready": available and (name not in {"hri.listen", "hri.ask"} or state.get("microphone_state") == "CAPTURING"),
                "owner": "host", "reason": None if available else "HRI_VOICE_SERVICE_UNAVAILABLE"}
                for name in self.capability_names}

    def call(self, action, parameters, *, invocation_id=None):
        with self._lock:
            if self._closed:
                raise RuntimeError("HRI_AUDIO_CLOSED")
            owner = self._owners.setdefault(invocation_id or "manual", uuid.uuid4().hex)
        return audio_request(self.root, action, parameters, owner=owner)

    def close_invocation(self, invocation_id):
        # STOP and skill cleanup only enqueue cancellation. Audio/network I/O
        # must never hold the host's motion/preemption lock.
        with self._lock:
            if invocation_id is None:
                self._pending.update(self._owners.values())
                self._owners.clear()
            else:
                owner = self._owners.pop(invocation_id, None)
                if owner is not None:
                    self._pending.add(owner)
            if not self._pending:
                if self._closed:
                    self._wake.set()
                return
            self._wake.set()
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._release_loop, name="r2b4-hri-release", daemon=True)
                self._thread.start()

    def _release_loop(self):
        while True:
            self._wake.wait()
            with self._lock:
                owners, self._pending = self._pending, set()
                self._wake.clear()
            for owner in owners:
                try:
                    audio_request(self.root, "hri.release", owner=owner, timeout_s=.3)
                except (OSError, RuntimeError, ValueError):
                    pass  # Service death/owner death and request deadline also revoke audio.
            with self._lock:
                if self._closed and not self._pending:
                    return

    def close(self):
        self._closed = True
        self.close_invocation(None)
