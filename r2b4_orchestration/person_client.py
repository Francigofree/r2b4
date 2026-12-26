"""Direct person consumer using the existing Following lifecycle and endpoint."""
from __future__ import annotations

import json
import os
from pathlib import Path
import secrets
import socket
import threading
import time

from r2b4_perception.person_protocol import MAX_PERSON_PACKET_BYTES


class ObjectClient:
    """All-class observations over the shared owner's bounded endpoint."""
    operation_prefix = "OBJECT"
    response_key = "objects"
    def __init__(self, root: Path, *, endpoint=None, manage_service=True, label=None):
        if label is not None and (not isinstance(label, str) or not 0 < len(label) <= 64):
            raise ValueError("invalid object label filter")
        self.label = label
        self.root = Path(root)
        self.endpoint = str(endpoint or self.root/"runtime/following_server.sock")
        self.manage_service = manage_service
        self.consumer = "person-host:"+str(os.getpid())+":"+secrets.token_hex(8)
        self._channel = self._lease = None
        self._peripherals = None
        self._request_id = 0
        self._lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._closed = threading.Event()
        self._cleanup_done = threading.Event()
        self._reading = self._cleanup_pending = False
        self.cleanup_error = None

    def _check_open(self):
        if self._closed.is_set():
            raise RuntimeError("OBJECT_CLIENT_CLOSED")

    def _request(self, operation):
        operation = self.operation_prefix+"_"+operation.rsplit("_", 1)[-1]
        with self._state_lock:
            self._check_open()
            if self._channel is None:
                self._channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                self._channel.settimeout(.3)
                self._channel.bind("\0r2b4-person-"+str(os.getpid())+"-"+secrets.token_hex(8))
            channel = self._channel
        self._request_id += 1
        request = dict(operation=operation, consumer=self.consumer, request_id=self._request_id)
        if self.label is not None:
            request["label"] = self.label
        channel.sendto(json.dumps(request, separators=(",", ":")).encode(), self.endpoint)
        deadline = time.monotonic()+.3
        while time.monotonic() < deadline:
            data = channel.recv(MAX_PERSON_PACKET_BYTES+1)
            if len(data) > MAX_PERSON_PACKET_BYTES:
                raise ValueError("person response exceeds bound")
            value = json.loads(data)
            if not isinstance(value, dict) or value.get("request_id") != self._request_id:
                continue
            if value.get("error"):
                raise RuntimeError(value["error"])
            return value[self.response_key]
        raise TimeoutError("person state unavailable")

    def snapshot(self):
        with self._lock:
            with self._state_lock:
                self._check_open()
                self._reading = True
            try:
                return self._snapshot()
            finally:
                with self._state_lock:
                    self._reading = False
                    self._settled_locked()

    def _snapshot(self):
        if self._lease is None and self.manage_service:
            if self._peripherals is None:
                from r2b4_hardware.peripheral_client import NativePeripheralClient
                # This client only keeps native odometry/SLAM alive for the
                # Following owner. Geometry arrives directly there; decoding
                # an unused 50 Hz measurement stream here wastes host CPU.
                peripherals = NativePeripheralClient(self.root, motion=False, stream=False)
                with self._state_lock:
                    revoked = self._closed.is_set()
                    if not revoked:
                        self._peripherals = peripherals
                if revoked:
                    peripherals.close()
                    raise RuntimeError("OBJECT_CLIENT_CLOSED")
            from tools import following_server
            lease = following_server.acquire(self.root, cancel_event=self._closed)
            with self._state_lock:
                revoked = self._closed.is_set()
                if not revoked:
                    self._lease = lease
            if revoked:
                try:
                    following_server.release(self.root, lease)
                except Exception as exc:
                    self.cleanup_error = type(exc).__name__+":"+str(exc)[:256]
                    raise
                raise RuntimeError("OBJECT_CLIENT_CLOSED")
        try:
            result = self._request("PERSON_ACQUIRE")
        except (OSError, ValueError, RuntimeError):
            self._check_open()
            raise
        self._check_open()
        return result

    def _settled_locked(self):
        if self._closed.is_set() and not self._reading and not self._cleanup_pending:
            self._cleanup_done.set()

    @property
    def cleanup_state(self):
        return {"state": "OPEN" if not self._closed.is_set() else "PENDING" if not self._cleanup_done.is_set()
                else "FAILED" if self.cleanup_error else "CLOSED", "error": self.cleanup_error}

    def close(self):
        # Revocation must not wait behind startup, a datagram read, or another
        # consumer's service lifecycle lock. Pending startup checks this event.
        with self._state_lock:
            if self._closed.is_set():
                return
            self._closed.set()
            channel, self._channel = self._channel, None
            lease, self._lease = self._lease, None
            peripherals, self._peripherals = self._peripherals, None
            self._cleanup_pending = lease is not None or peripherals is not None
        if channel is not None:
            try:
                channel.setblocking(False)
                request = dict(operation=self.operation_prefix+"_RELEASE", consumer=self.consumer,
                               request_id=self._request_id+1)
                channel.sendto(json.dumps(request, separators=(",", ":")).encode(), self.endpoint)
            except OSError:
                pass
            channel.close()
        if lease is not None or peripherals is not None:
            threading.Thread(target=self._release, args=(lease, peripherals),
                name="r2b4-object-release", daemon=True).start()
        else:
            with self._state_lock:
                self._settled_locked()

    def _release(self, lease, peripherals):
        try:
            if lease is not None:
                from tools import following_server
                following_server.release(self.root, lease)
        except Exception as exc:
            self.cleanup_error = type(exc).__name__+":"+str(exc)[:256]
        finally:
            try:
                if peripherals is not None:
                    peripherals.close()
            except Exception as exc:
                self.cleanup_error = self.cleanup_error or type(exc).__name__+":"+str(exc)[:256]
            finally:
                with self._state_lock:
                    self._cleanup_pending = False
                    self._settled_locked()


class PersonClient(ObjectClient):
    """Person-only compatibility view over the same shared object tracks."""
    operation_prefix = "PERSON"
    response_key = "person"
