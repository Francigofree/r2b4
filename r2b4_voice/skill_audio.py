"""Bounded skill requests served by the existing single microphone owner.

Only text and receipts cross this local socket. PCM, wake detection and audio
devices stay in VoiceConversationService. Submission never waits for audio I/O.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import socket
import struct
import threading
import time
import uuid

MAX_MESSAGE = 16_384
TERMINAL = frozenset({"PLAYED", "HEARD", "TIMEOUT", "CANCELLED", "FAILED"})


def audio_socket_path(root):
    from r2b4_orchestration.robot_protocol import socket_path_for
    return socket_path_for(Path(root)).with_suffix(".audio.sock")


def _process_identity(pid):
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return None if fields[0] in {"Z", "X"} else fields[19]
    except (OSError, IndexError):
        return None


def _receive(conn):
    with conn.makefile("rb") as stream:
        line = stream.readline(MAX_MESSAGE + 1)
    if not line.endswith(b"\n") or len(line) > MAX_MESSAGE:
        raise ValueError("invalid audio message size")
    value = json.loads(line)
    if not isinstance(value, dict):
        raise ValueError("audio request must be an object")
    return value


def audio_request(root, action, parameters=None, *, owner="manual", timeout_s=.5):
    payload = json.dumps({"action": action, "parameters": parameters or {}, "owner": owner},
                         allow_nan=False).encode() + b"\n"
    if len(payload) > MAX_MESSAGE:
        raise ValueError("audio request too large")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
        conn.settimeout(timeout_s)
        try:
            conn.connect(str(audio_socket_path(root)))
            conn.sendall(payload)
            response = _receive(conn)
        except socket.timeout as exc:
            raise RuntimeError("HRI_VOICE_SERVICE_TIMEOUT") from exc
        except OSError as exc:
            raise RuntimeError("HRI_VOICE_SERVICE_UNAVAILABLE") from exc
    if response.get("error"):
        raise RuntimeError(response["error"])
    return response["result"]


@dataclass
class AudioJob:
    job_id: str
    action: str
    parameters: dict
    owner: tuple
    deadline: float
    status: str = "QUEUED"
    result: dict = field(default_factory=dict)
    cancelled: threading.Event = field(default_factory=threading.Event)

    def is_set(self):
        return (self.cancelled.is_set() or time.monotonic() >= self.deadline
                or self.owner[1] is None
                or _process_identity(self.owner[0]) != self.owner[1])

    def snapshot(self):
        return {"job_id": self.job_id, "status": self.status, **self.result}


class SkillAudioRequests:
    """One admitted request at a time; terminal receipts have bounded retention."""

    def __init__(self):
        self._lock = threading.RLock()
        self._jobs = OrderedDict()
        self._released = OrderedDict()
        self._closed = False

    def _reap(self):
        for job in self._jobs.values():
            if job.status not in TERMINAL and job.is_set():
                if job.status == "QUEUED":
                    job.result["microphone_released"] = True
                job.status = "TIMEOUT" if time.monotonic() >= job.deadline else "CANCELLED"
                job.cancelled.set()

    def request(self, action, parameters, *, pid=None, owner="manual"):
        pid = os.getpid() if pid is None else pid
        if not isinstance(owner, str) or not 1 <= len(owner) <= 128:
            raise ValueError("invalid audio owner")
        identity = (pid, _process_identity(pid), owner)
        if not isinstance(parameters, dict):
            raise ValueError("audio parameters must be an object")
        with self._lock:
            self._reap()
            if action == "hri.state":
                if parameters:
                    raise ValueError("hri.state accepts no parameters")
                return {"available": not self._closed,
                        "busy": any(j.status not in TERMINAL for j in self._jobs.values())}
            if action == "hri.release":
                if parameters:
                    raise ValueError("hri.release accepts no parameters")
                self._released[identity] = None
                while len(self._released) > 128:
                    self._released.popitem(last=False)
                for job in self._jobs.values():
                    if job.owner == identity and job.status not in TERMINAL:
                        job.cancelled.set()
                self._reap()
                return {"status": "RELEASED"}
            if action in {"hri.job", "hri.cancel"}:
                if set(parameters) != {"job_id"} or not isinstance(parameters["job_id"], str):
                    raise ValueError("job_id required")
                job = self._jobs.get(parameters["job_id"])
                if job is None or job.owner != identity:
                    raise RuntimeError("HRI_JOB_UNAVAILABLE")
                if action == "hri.cancel" and job.status not in TERMINAL:
                    job.cancelled.set()
                    self._reap()
                return job.snapshot()
            if action not in {"hri.speak", "hri.listen", "hri.ask"}:
                raise ValueError("unknown audio action")
            allowed = {"timeout_s", "text"} if action in {"hri.speak", "hri.ask"} else {"timeout_s"}
            if set(parameters) - allowed:
                raise ValueError("unknown audio parameters")
            timeout = parameters.get("timeout_s", 10 if action == "hri.listen" else 30)
            if type(timeout) not in (int, float) or not math.isfinite(timeout) or not .1 <= timeout <= 120:
                raise ValueError("audio timeout_s must be within [0.1, 120]")
            if action in {"hri.speak", "hri.ask"}:
                text = parameters.get("text")
                if not isinstance(text, str) or not text.strip() or len(text) > 2000:
                    raise ValueError("audio speech requires 1..2000 text characters")
            if self._closed:
                raise RuntimeError("HRI_VOICE_SERVICE_UNAVAILABLE")
            if identity in self._released:
                raise RuntimeError("HRI_OWNER_RELEASED")
            if any(j.status not in TERMINAL for j in self._jobs.values()):
                raise RuntimeError("HRI_AUDIO_BUSY")
            job = AudioJob(uuid.uuid4().hex, action, dict(parameters), identity, time.monotonic() + timeout)
            self._jobs[job.job_id] = job
            while len(self._jobs) > 32:
                self._jobs.popitem(last=False)
            return job.snapshot()

    def take(self):
        with self._lock:
            self._reap()
            for job in self._jobs.values():
                if job.status == "QUEUED":
                    job.status = "RUNNING"
                    return job
        return None

    def pending(self):
        with self._lock:
            self._reap()
            return any(job.status == "QUEUED" for job in self._jobs.values())

    def finish(self, job, status, **result):
        with self._lock:
            self._reap()
            if job.status not in TERMINAL:
                job.status, job.result = status, {**job.result, **result}
            return job.snapshot()

    def released(self, job, **receipt):
        """The device owner confirms release even after a timeout/cancel receipt."""
        with self._lock:
            job.result.update(receipt, microphone_released=True)

    def cancel_all(self):
        with self._lock:
            for job in self._jobs.values():
                if job.status not in TERMINAL:
                    job.cancelled.set()
            self._reap()

    def close(self):
        with self._lock:
            self._closed = True
            self.cancel_all()


class SkillAudioServer:
    """Same-user local control only; never opens audio hardware or starts V3."""

    def __init__(self, root, requests, *, state_reader=None):
        self.path = audio_socket_path(root)
        self.requests = requests
        self.state_reader = state_reader or (lambda: {})
        self._stop = threading.Event()
        self._socket = None
        self._thread = None

    def start(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.unlink(missing_ok=True)  # Caller holds the wake-instance lock.
        self._socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._socket.bind(str(self.path))
        self.path.chmod(0o600)
        self._socket.listen(4)
        self._socket.settimeout(.1)
        self._thread = threading.Thread(target=self._run, name="r2b4-skill-audio", daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                conn, _ = self._socket.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with conn:
                conn.settimeout(.2)
                try:
                    pid, uid, _ = struct.unpack("3i", conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                    if uid != os.getuid():
                        raise RuntimeError("audio peer user mismatch")
                    request = _receive(conn)
                    result = self.requests.request(request.get("action"), request.get("parameters", {}),
                                                   pid=pid, owner=request.get("owner", "manual"))
                    if request.get("action") == "hri.state":
                        result.update(self.state_reader())
                    response = {"result": result}
                except Exception as exc:
                    response = {"error": f"{type(exc).__name__}:{exc}"}
                try:
                    conn.sendall(json.dumps(response, allow_nan=False).encode() + b"\n")
                except OSError:
                    pass

    def close(self):
        self.requests.close()
        self._stop.set()
        if self._socket is not None:
            self._socket.close()
        if self._thread is not None:
            self._thread.join(timeout=.5)
        self.path.unlink(missing_ok=True)
