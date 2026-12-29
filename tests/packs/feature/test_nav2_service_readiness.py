"""Current service/lifecycle readiness never depends on passive disk output."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_navigation.service_readiness import (
    PROBE_MAX_AGE_NS, probe_service, readiness_response,
)
from r2b4_orchestration.status_writer import Nav2StatusWriter


@contextmanager
def service(path, change=lambda packet, reply: reply):
    channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    channel.bind(str(path))
    channel.settimeout(.05)
    stopped = threading.Event()

    def run():
        while not stopped.is_set():
            try:
                data, address = channel.recvfrom(4096)
            except socket.timeout:
                continue
            packet = json.loads(data)
            now = time.monotonic_ns()
            reply = readiness_response(packet, pid=packet["expected_pid"], service="following",
                state="RUNNING", lifecycle=dict(active=True, last_response_checked_ns=now), now_ns=now)
            reply = change(packet, reply)
            channel.sendto(json.dumps(reply).encode(), address)

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    try:
        yield
    finally:
        stopped.set()
        worker.join(timeout=1.)
        channel.close()
        assert not worker.is_alive()


def test_live_probe_survives_blocked_passive_status_write(tmp_path, monkeypatch):
    from tools import nav2_planner as host
    entered, release = threading.Event(), threading.Event()
    target = tmp_path/"bridge.json"
    original = Path.write_text

    def blocked(path, content, *args, **kwargs):
        if path == target.with_suffix(".tmp"):
            entered.set()
            assert release.wait(3.)
        return original(path, content, *args, **kwargs)

    paths = dict(state=tmp_path/"supervisor.json", status=target,
        socket=tmp_path/"follow.sock", work=tmp_path)
    state = dict(state="RUNNING", pid=os.getpid(), bridge_pid=os.getpid())
    monkeypatch.setattr(host, "_paths", lambda *args: paths)
    monkeypatch.setattr(host, "_owned", lambda *args: True)
    monkeypatch.setattr(host, "_child_process_status", lambda *args: {
        str(os.getpid()): dict(pid=os.getpid(), running=True)})

    def read(path):
        assert path != target, "startup must never read passive diagnostics"
        return state

    monkeypatch.setattr(host, "_read_json", read)
    monkeypatch.setattr(Path, "write_text", blocked)
    writer = Nav2StatusWriter(target)
    try:
        writer.publish('{"state":"RUNNING"}')
        assert entered.wait(1.)
        with service(paths["socket"]):
            current = host._wait_ready(tmp_path, os.getpid(), service="following")
            assert current["ready"] and current["readiness_probe"]["reason"] == "READY"
            assert writer.snapshot()["written"] == 0
            assert not target.exists()
    finally:
        release.set()
        assert writer.close()


@pytest.mark.parametrize("field,value,reason", [
    ("token", "0"*32, "READINESS_INVALID_REPLY"),
    ("pid", -1, "READINESS_INVALID_REPLY"),
    ("service", "navigation", "READINESS_INVALID_REPLY"),
    ("observed_monotonic_ns", 1, "READINESS_INVALID_REPLY"),
    ("lifecycle_status", {"active": True, "last_response_checked_ns": 1}, "LIFECYCLE_STALE"),
    ("lifecycle_status", {"active": False}, "LIFECYCLE_INACTIVE"),
])
def test_replayed_or_invalid_readiness_cannot_pass(tmp_path, field, value, reason):
    path = tmp_path/"service.sock"
    with service(path, lambda packet, reply: {**reply, field: value}):
        result = probe_service(path, pid=os.getpid(), service="following")
    assert not result["ready"] and result["reason"] == reason


def test_claimed_pid_cannot_replace_kernel_peer_identity(tmp_path):
    path = tmp_path/"service.sock"
    with service(path):
        result = probe_service(path, pid=os.getpid()+1, service="following")
    assert not result["ready"] and result["reason"] == "READINESS_PEER_MISMATCH"


def test_missing_or_unresponsive_service_is_bounded(tmp_path):
    path = tmp_path/"service.sock"
    missing = probe_service(path, pid=os.getpid(), service="following")
    assert not missing["ready"]
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
        channel.bind(str(path))
        started = time.monotonic()
        result = probe_service(path, pid=os.getpid(), service="following", timeout_s=.03)
    assert result["reason"] == "READINESS_TIMEOUT" and not result["ready"]
    assert time.monotonic()-started < .3


def test_old_probe_cannot_be_answered_with_a_new_observation():
    now = time.monotonic_ns()
    packet = dict(operation="SERVICE_READINESS", token="a"*32, service="following",
        expected_pid=os.getpid(), requested_ns=now-PROBE_MAX_AGE_NS-1)
    assert readiness_response(packet, pid=os.getpid(), service="following", state="RUNNING",
        lifecycle=dict(active=True, last_response_checked_ns=now), now_ns=now) is None


def test_cold_service_can_become_ready_after_bootstrap_without_extending_lifecycle_freshness(tmp_path, monkeypatch):
    from tools import nav2_planner as host
    now = [0.]
    ready_at = host._COLD_BOOTSTRAP_TIMEOUT_S+10
    monkeypatch.setattr(host, "time", SimpleNamespace(monotonic=lambda: now[0],
        sleep=lambda seconds: now.__setitem__(0, now[0]+seconds)))

    def status(*args, **kwargs):
        assert kwargs["include_observation"] is False
        return dict(pid=10, running=True, state="RUNNING" if now[0] >= ready_at else "STARTING",
                    ready=now[0] >= ready_at)

    monkeypatch.setattr(host, "status", status)
    assert host._wait_ready(tmp_path, 10)["ready"]
    assert ready_at <= now[0] < host._STARTUP_TIMEOUT_S
