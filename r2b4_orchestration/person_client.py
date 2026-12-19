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

    def _request(self, operation):
        operation = self.operation_prefix+"_"+operation.rsplit("_", 1)[-1]
        if self._channel is None:
            self._channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            self._channel.settimeout(.3)
            self._channel.bind("\0r2b4-person-"+str(os.getpid())+"-"+secrets.token_hex(8))
        self._request_id += 1
        request = dict(operation=operation, consumer=self.consumer, request_id=self._request_id)
        if self.label is not None:
            request["label"] = self.label
        self._channel.sendto(json.dumps(request, separators=(",", ":")).encode(), self.endpoint)
        deadline = time.monotonic()+.3
        while time.monotonic() < deadline:
            data = self._channel.recv(MAX_PERSON_PACKET_BYTES+1)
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
            if self._lease is None and self.manage_service:
                if self._peripherals is None:
                    from r2b4_hardware.peripheral_client import NativePeripheralClient
                    self._peripherals = NativePeripheralClient(self.root, motion=False)
                from tools import following_server
                self._lease = following_server.acquire(self.root)
            return self._request("PERSON_ACQUIRE")

    def close(self):
        with self._lock:
            self._close()

    def _close(self):
        try:
            if self._channel is not None:
                try:
                    self._request("PERSON_RELEASE")
                except (OSError, ValueError, RuntimeError):
                    pass
                self._channel.close()
                self._channel = None
        finally:
            try:
                if self._lease is not None:
                    from tools import following_server
                    following_server.release(self.root, self._lease)
                    self._lease = None
            finally:
                if self._peripherals is not None:
                    self._peripherals.close()
                    self._peripherals = None


class PersonClient(ObjectClient):
    """Person-only compatibility view over the same shared object tracks."""
    operation_prefix = "PERSON"
    response_key = "person"
