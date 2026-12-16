"""V3 vision service edge; SDK transport lives independently of the executor."""
from __future__ import annotations

import json
import os
import secrets
import select
import socket
import tempfile
import threading
import time
from pathlib import Path

from r2b4_orchestration.vision_client import (
    VisionClient, VisionSession, default_vision_media_socket_path,
    recv_line, recv_json_line, send_json_line,
)
from r2b4_orchestration.vision_contracts import (
    CameraJpegMetadata, VisionJpeg, MAX_JPEG_BYTES, MAX_METADATA_BYTES,
)


class VisionMediaServer:
    """Serve bounded sessions on the sole independent camera owner."""

    def __init__(self, owner, socket_path: str | Path | None = None, *, photo_timeout_s: float = 5.0) -> None:
        self.owner = owner
        self.socket_path = Path(socket_path) if socket_path is not None else default_vision_media_socket_path()
        self.photo_timeout_s = float(photo_timeout_s)
        self._stop = threading.Event()
        self._server: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._clients = threading.BoundedSemaphore(12)
        self._capture_lock = threading.Lock()
        self._connections: set[socket.socket] = set()
        self._connections_lock = threading.Lock()

    def start(self) -> None:
        self.socket_path.parent.mkdir(parents=True, exist_ok=True)
        self.socket_path.unlink(missing_ok=True)
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        server.bind(str(self.socket_path))
        os.chmod(self.socket_path, 0o600)
        server.listen(12)
        server.settimeout(0.2)
        self._server = server
        self._thread = threading.Thread(target=self._serve, name="vision-media", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._server is not None:
            self._server.close()
        with self._connections_lock:
            for conn in tuple(self._connections):
                try:
                    conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
        if self._thread is not None:
            self._thread.join(timeout=1)
        self.socket_path.unlink(missing_ok=True)

    def _serve(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            if not self._clients.acquire(blocking=False):
                conn.close()
                continue
            with self._connections_lock:
                self._connections.add(conn)
            threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn: socket.socket) -> None:
        demand = None
        image_mode = False
        observation_sessions = None
        try:
            conn.settimeout(15)
            parts = recv_line(conn, 128).decode("ascii").split()
            if len(parts) != 2 or parts[0] != "R2B4VISION1":
                raise ValueError("expected canonical vision request")
            command = parts[1]
            if command == "STATUS":
                send_json_line(conn, self.owner.status())
                return
            if command in {"ON", "OFF"}:
                self.owner.set_manual_demand(command == "ON")
                send_json_line(conn, self.owner.status())
                return
            if command == "SKILL":
                from .skill_observation import ObservationSessions
                observation_sessions = ObservationSessions(self.owner, self._capture)
                send_json_line(conn, {"status": "CONNECTED", "monotonic_ns": time.monotonic_ns()})
                conn.settimeout(None)
                while not self._stop.is_set():
                    request = recv_json_line(conn)
                    try:
                        result = observation_sessions.call(request["name"], request.get("parameters", {}))
                        send_json_line(conn, {"result": result})
                    except Exception as exc:
                        send_json_line(conn, {"failure": f"{type(exc).__name__}:{exc}"[:300]})
                return
            if command not in {"PERSON", "IMAGE", "PHOTO"}:
                raise ValueError("unknown vision request")
            photo_request = None
            if command == "PHOTO":
                photo_request = recv_json_line(conn)
                target = Path(photo_request["output"]).resolve()
                root = getattr(self.owner, "project_root", Path(__file__).resolve().parents[2])
                target.relative_to(root)
                if target.suffix.lower() not in {".jpg", ".jpeg"} or target.exists():
                    raise ValueError("photo evidence requires a new JPEG below project root")
                if photo_request["stream"] not in {"lores", "main"}:
                    raise ValueError("invalid photo stream")
            demand = self.owner.acquire(person=command == "PERSON")
            generation = self.owner.generation
            if command == "PHOTO":
                result = self._capture(photo_request["stream"], generation)
                with target.open("xb") as output:
                    output.write(result.image_bytes)
                send_json_line(conn, {"metadata": result.metadata.to_jsonable(),
                    "owner_generation": generation, "maximum_age_ns": self.owner.maximum_age_ns})
                return
            if command == "PERSON":
                while not self._stop.is_set():
                    send_json_line(conn, self.owner.control_state(generation))
                    readable, _, _ = select.select([conn], [], [], 0.05)
                    if readable:
                        if not conn.recv(1):
                            return
                        raise ValueError("person session is receive-only")
                return
            image_mode = True
            send_json_line(conn, {"owner_generation": generation,
                                  "maximum_age_ns": self.owner.maximum_age_ns})
            # An image session may wait between observations, holding demand
            # until its consumer disconnects (video and provider sessions).
            conn.settimeout(None)
            while not self._stop.is_set():
                request = recv_line(conn, 128).decode("ascii").split()
                if len(request) != 2 or request[0] != "OBSERVE" or request[1] not in {"lores", "main"}:
                    raise ValueError("invalid observation request")
                result = self._capture(request[1], generation)
                metadata = json.dumps(result.metadata.to_jsonable(), separators=(",", ":")).encode()
                if len(metadata) > MAX_METADATA_BYTES:
                    raise ValueError("image metadata exceeded its bound")
                conn.settimeout(5)
                conn.sendall(f"OK {len(metadata)} {len(result.image_bytes)}\n".encode())
                conn.sendall(metadata)
                conn.sendall(result.image_bytes)
                conn.settimeout(None)
        except (EOFError, BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            try:
                message = f"{type(exc).__name__}:{exc}".replace("\n", " ")[:300]
                if image_mode:
                    conn.sendall(f"ERR {message}\n".encode())
                else:
                    send_json_line(conn, {"error": message})
            except OSError:
                pass
        finally:
            try:
                if observation_sessions is not None:
                    observation_sessions.close()
                if demand is not None:
                    self.owner.release(demand)
            finally:
                conn.close()
                with self._connections_lock:
                    self._connections.discard(conn)
                self._clients.release()

    def _capture(self, stream_name: str, generation: str) -> VisionJpeg:
        if not self._capture_lock.acquire(timeout=self.photo_timeout_s):
            raise RuntimeError("vision observation busy")
        target = Path(tempfile.gettempdir()) / f"r2b4-vision-{os.getpid()}-{secrets.token_hex(8)}.jpg"
        try:
            camera = self.owner.camera_for_generation(generation)
            if not camera.request_jpeg(target, stream_name=stream_name):
                raise RuntimeError("camera JPEG request busy")
            deadline = time.monotonic() + self.photo_timeout_s
            while time.monotonic() < deadline:
                status = camera.get_photo_status()
                if status.last_error:
                    raise RuntimeError(status.last_error)
                if status.last_output == str(target) and status.last_metadata is not None:
                    metadata = status.last_metadata
                    self.owner.camera_for_generation(generation)
                    metadata.require_fresh(time.monotonic_ns(), generation=generation,
                                           maximum_age_ns=self.owner.maximum_age_ns)
                    with target.open("rb") as source:
                        payload = source.read(MAX_JPEG_BYTES + 1)
                    return VisionJpeg(payload, metadata)
                time.sleep(0.01)
            raise TimeoutError("camera JPEG was not produced")
        finally:
            try:
                cancel = getattr(locals().get("camera"), "cancel_jpeg", None)
                if callable(cancel):
                    cancel(target)
                target.unlink(missing_ok=True)
            finally:
                self._capture_lock.release()


__all__ = ["VisionClient", "VisionSession", "VisionMediaServer", "default_vision_media_socket_path"]
