"""Bounded vision sessions and direct calibrated-image egress, outside control."""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from .vision_contracts import CameraJpegMetadata, VisionJpeg, MAX_JPEG_BYTES, MAX_METADATA_BYTES

MAX_STATE_BYTES = 65536


def default_vision_media_socket_path() -> Path:
    raw = os.environ.get("R2B4_VISION_MEDIA_SOCKET", "").strip()
    return Path(raw) if raw else Path(tempfile.gettempdir()) / f"r2b4_vision_media_{os.getuid()}.sock"


def _receive(conn: socket.socket, size: int, deadline=None, cancel_event=None) -> bytes:
    while True:
        if cancel_event is not None and cancel_event.is_set():
            raise TimeoutError("vision observation cancelled")
        if deadline is not None:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("vision observation deadline reached")
            conn.settimeout(min(remaining, 0.02) if cancel_event is not None else remaining)
        try:
            return conn.recv(size)
        except socket.timeout:
            if cancel_event is None:
                raise


def recv_line(conn: socket.socket, limit: int = MAX_STATE_BYTES, *, deadline=None, cancel_event=None) -> bytes:
    data = bytearray()
    while len(data) < limit:
        part = _receive(conn, 1, deadline, cancel_event)
        if not part:
            raise EOFError("vision owner disconnected")
        if part == b"\n":
            return bytes(data)
        data.extend(part)
    raise ValueError("vision transport exceeded its bound")


def recv_json_line(conn: socket.socket, *, reader=None, deadline=None, cancel_event=None) -> dict:
    if reader is None:
        payload = recv_line(conn, deadline=deadline, cancel_event=cancel_event)
    else:
        payload = reader.readline(MAX_STATE_BYTES + 1)
        if not payload:
            raise EOFError("vision owner disconnected")
        if len(payload) > MAX_STATE_BYTES or not payload.endswith(b"\n"):
            raise ValueError("vision transport exceeded its bound")
    value = json.loads(payload)
    if not isinstance(value, dict):
        raise ValueError("invalid vision state")
    if value.get("error"):
        raise RuntimeError(str(value["error"]))
    return value


def send_json_line(conn: socket.socket, value: dict) -> None:
    payload = json.dumps(value, separators=(",", ":"), allow_nan=False).encode()
    if len(payload) > MAX_STATE_BYTES:
        raise ValueError("vision state exceeded its bound")
    conn.sendall(payload + b"\n")


def _recv_exact(conn: socket.socket, size: int, *, deadline=None, cancel_event=None) -> bytes:
    payload = bytearray()
    while len(payload) < size:
        part = _receive(conn, min(65536, size - len(payload)), deadline, cancel_event)
        if not part:
            raise EOFError("incomplete vision payload")
        payload.extend(part)
    return bytes(payload)


class VisionClient:
    """A consumer; owner launch is lazy and independent of robot lifecycle."""

    def __init__(self, socket_path: str | Path | None = None, *, root: str | Path | None = None,
                 timeout_s: float = 15.0, owner_python: str | Path | None = None, allow_launch: bool = True) -> None:
        self.socket_path = Path(socket_path) if socket_path is not None else default_vision_media_socket_path()
        self.root = Path(root) if root is not None else Path(__file__).resolve().parents[1]
        self.owner_python = None if owner_python is None else str(Path(owner_python))
        if type(allow_launch) is not bool:
            raise TypeError("allow_launch must be bool")
        self.allow_launch = allow_launch
        if self.owner_python is not None and not Path(self.owner_python).is_absolute():
            raise ValueError("vision owner requires an absolute native Python path")
        self.timeout_s = float(timeout_s)
        if not 0.1 <= self.timeout_s <= 30:
            raise ValueError("vision timeout must be within [0.1, 30]")

    def _connect(self, *, deadline=None, cancel_event=None) -> socket.socket:
        conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            if cancel_event is not None and cancel_event.is_set():
                raise TimeoutError("vision observation cancelled")
            remaining = self.timeout_s if deadline is None else deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("vision observation deadline reached")
            conn.settimeout(min(self.timeout_s, remaining))
            conn.connect(str(self.socket_path))
        except BaseException:
            conn.close()
            raise
        return conn

    def connect(self, *, launch: bool = True, deadline=None, cancel_event=None) -> socket.socket:
        own_deadline = time.monotonic() + self.timeout_s
        deadline = own_deadline if deadline is None else min(deadline, own_deadline)
        try:
            return self._connect(deadline=deadline, cancel_event=cancel_event)
        except (FileNotFoundError, ConnectionRefusedError):
            if not launch or not self.allow_launch:
                raise
        # The service performs single-owner election before binding; simultaneous
        # first consumers therefore never open two physical devices.
        launch_options = {}
        if self.owner_python is not None:
            # A ROS consumer uses another Python ABI and library environment.
            # The physical camera owner must run in its native environment.
            env = dict(os.environ)
            for key in ("PYTHONHOME", "LD_LIBRARY_PATH", "LD_PRELOAD"):
                env.pop(key, None)
            env["PYTHONPATH"] = str(self.root)
            launch_options["env"] = env
        subprocess.Popen(
            [self.owner_python or sys.executable, "-m", "r2b4_perception.vision_owner", "--root", str(self.root),
             "--socket", str(self.socket_path)],
            cwd=self.root, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, start_new_session=True, close_fds=True,
            **launch_options,
        )
        while time.monotonic() < deadline:
            try:
                return self._connect(deadline=deadline, cancel_event=cancel_event)
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(0.025)
        raise RuntimeError("VISION_OWNER_UNAVAILABLE")

    def status(self) -> dict[str, object]:
        try:
            conn = self.connect(launch=False)
        except OSError as exc:
            failed = self.socket_path.exists() or not isinstance(exc, (FileNotFoundError, ConnectionRefusedError))
            return {"running": False, "camera_state": "FAILED" if failed else "OFF", "detector_running": False,
                    "consumers": 0, "manual_demand": False, "owner_generation": "",
                    "last_error": f"VISION_UNAVAILABLE:{type(exc).__name__}:{exc}"[:256] if failed else None,
                    "owner_pid": None}
        with conn:
            try:
                conn.settimeout(min(self.timeout_s, 0.5))
                conn.sendall(b"R2B4VISION1 STATUS\n")
                return recv_json_line(conn)
            except (OSError, EOFError, RuntimeError, ValueError) as exc:
                return {"running": False, "camera_state": "FAILED", "detector_running": False,
                        "consumers": 0, "manual_demand": False, "owner_generation": "",
                        "last_error": f"VISION_UNAVAILABLE:{type(exc).__name__}:{exc}"[:256], "owner_pid": None}

    def set_manual_demand(self, active: bool) -> dict[str, object]:
        if type(active) is not bool:
            raise TypeError("active must be bool")
        if not active:
            try:
                conn = self.connect(launch=False)
            except (FileNotFoundError, ConnectionRefusedError):
                return self.status()
        else:
            conn = self.connect()
        with conn:
            conn.sendall(b"R2B4VISION1 ON\n" if active else b"R2B4VISION1 OFF\n")
            return recv_json_line(conn)

    def session(self) -> VisionSession:
        return VisionSession(self)

    def person_session(self, *, cancel_event=None):
        """Receive the owner's existing compact PERSON stream; no image demand."""
        return VisionPersonSession(self, cancel_event=cancel_event)

    def save_photo(self, output: str | Path, *, stream_name: str = "lores") -> CameraJpegMetadata:
        """Producer-side evidence save; only lineage returns to the caller."""
        if stream_name not in {"lores", "main"}:
            raise ValueError("stream_name must be lores or main")
        with self.connect() as conn:
            conn.sendall(b"R2B4VISION1 PHOTO\n")
            send_json_line(conn, {"output": str(Path(output).resolve()), "stream": stream_name})
            reply = recv_json_line(conn)
            metadata = CameraJpegMetadata.from_jsonable(reply["metadata"])
            metadata.require_fresh(time.monotonic_ns(), generation=reply["owner_generation"],
                                   maximum_age_ns=reply["maximum_age_ns"])
            return metadata

    def observe(self, *, stream_name: str = "lores", deadline=None, cancel_event=None) -> VisionJpeg:
        own_deadline = time.monotonic() + self.timeout_s
        deadline = own_deadline if deadline is None else min(deadline, own_deadline)
        with VisionSession(self, deadline=deadline, cancel_event=cancel_event) as session:
            return session.observe(stream_name=stream_name)


class VisionPersonSession:
    def __init__(self, client, *, cancel_event=None):
        self.client, self.cancel_event = client, cancel_event
        self.conn = self.reader = None

    def __enter__(self):
        self.conn = self.client.connect(cancel_event=self.cancel_event)
        try:
            self.conn.sendall(b"R2B4VISION1 PERSON\n")
            self.conn.settimeout(None)
            self.reader = self.conn.makefile("rb")
            return self
        except BaseException:
            self.close()
            raise

    def read(self):
        if self.conn is None:
            raise RuntimeError("person session is closed")
        return recv_json_line(self.conn, reader=self.reader)

    def close(self):
        conn, self.conn = self.conn, None
        if conn is not None:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()

    def __exit__(self, *_):
        self.close()
        if self.reader is not None:
            self.reader.close()
            self.reader = None


class VisionSession:
    """Socket lifetime holds one image demand; disconnect releases it."""

    def __init__(self, client: VisionClient, *, deadline=None, cancel_event=None) -> None:
        self.client = client
        self.conn: socket.socket | None = None
        self.generation = ""
        self.maximum_age_ns = 250_000_000
        self.deadline = deadline
        self.cancel_event = cancel_event

    def __enter__(self) -> VisionSession:
        conn = self.client.connect(deadline=self.deadline, cancel_event=self.cancel_event)
        try:
            conn.sendall(b"R2B4VISION1 IMAGE\n")
            hello = recv_json_line(conn, deadline=self.deadline, cancel_event=self.cancel_event)
            self.generation = str(hello["owner_generation"])
            self.maximum_age_ns = int(hello["maximum_age_ns"])
            if not self.generation or self.maximum_age_ns <= 0:
                raise ValueError("invalid vision session")
            self.conn = conn
            return self
        except BaseException:
            conn.close()
            raise

    def observe(self, *, stream_name: str = "lores") -> VisionJpeg:
        if stream_name not in {"lores", "main"}:
            raise ValueError("stream_name must be lores or main")
        conn = self.conn
        if conn is None:
            raise RuntimeError("vision session is closed")
        conn.sendall(f"OBSERVE {stream_name}\n".encode())
        header = recv_line(conn, 1024, deadline=self.deadline, cancel_event=self.cancel_event).decode()
        if header.startswith("ERR "):
            raise RuntimeError(header[4:])
        parts = header.split()
        if len(parts) != 3 or parts[0] != "OK":
            raise ValueError("invalid vision image header")
        metadata_size, image_size = map(int, parts[1:])
        if not 1 <= metadata_size <= MAX_METADATA_BYTES or not 1 <= image_size <= MAX_JPEG_BYTES:
            raise ValueError("vision image exceeded its bound")
        metadata = CameraJpegMetadata.from_jsonable(json.loads(_recv_exact(conn, metadata_size, deadline=self.deadline, cancel_event=self.cancel_event)))
        payload = _recv_exact(conn, image_size, deadline=self.deadline, cancel_event=self.cancel_event)
        metadata.require_fresh(time.monotonic_ns(), generation=self.generation,
                               maximum_age_ns=self.maximum_age_ns)
        if metadata.stream != stream_name:
            raise RuntimeError("VISION_STREAM_MISMATCH")
        return VisionJpeg(payload, metadata)

    def __exit__(self, *_: object) -> None:
        if self.conn is not None:
            self.conn.close()
            self.conn = None


