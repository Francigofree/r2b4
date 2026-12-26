"""Revoking a non-motion observation never waits for its pending owner I/O."""
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.person_client import ObjectClient
from tools import following_server, ros_service_demand
from r2b4_hardware import peripheral_client


@pytest.mark.parametrize("stage", ["constructor", "acquire", "read", "release"])
def test_close_revokes_pending_observation_and_reports_cleanup_separately(tmp_path, monkeypatch, stage):
    entered, finish = threading.Event(), threading.Event()
    calls, errors, replies = [], [], []

    def wait(where):
        if stage == where:
            entered.set()
            assert finish.wait(3)

    def peripherals(root, *, motion, stream):
        assert motion is False and stream is False
        calls.append("native")
        wait("constructor")
        return SimpleNamespace(close=lambda: calls.append("native.close"))

    def acquire(root, *, cancel_event):
        calls.append("acquire")
        wait("acquire")
        if cancel_event.is_set():
            raise RuntimeError("ROS consumer revoked during startup")
        return {"token": "own"}

    def release(root, lease):
        assert lease["token"] == "own"
        wait("release")
        calls.append("release")

    monkeypatch.setattr(peripheral_client, "NativePeripheralClient", peripherals)
    monkeypatch.setattr(following_server, "acquire", acquire)
    monkeypatch.setattr(following_server, "release", release)
    client = ObjectClient(tmp_path, manage_service=stage != "read")

    def request(operation):
        wait("read")
        return {"running": True, "objects": []}
    monkeypatch.setattr(client, "_request", request)

    def read():
        try:
            replies.append(client.snapshot())
        except RuntimeError as exc:
            errors.append(str(exc))

    thread = threading.Thread(target=read)
    thread.start()
    if stage == "release":
        thread.join(2)
        assert not thread.is_alive() and len(replies) == 1
    else:
        assert entered.wait(2)
    started = time.monotonic()
    client.close()
    client.close()
    assert time.monotonic()-started < .2
    assert client.cleanup_state["state"] == "PENDING"
    assert not client._cleanup_done.is_set()
    if stage == "release":
        assert entered.wait(2)
    finish.set()
    thread.join(2)
    assert not thread.is_alive()
    assert client._cleanup_done.wait(2)
    assert client.cleanup_state == {"state": "CLOSED", "error": None}
    if stage != "release":
        assert errors and not replies
    if stage == "constructor":
        assert calls == ["native", "native.close"]
    if stage in {"acquire", "release"}:
        assert calls.count("native.close") == 1
        assert calls.count("release") == (stage == "release")
    with pytest.raises(RuntimeError, match="CLOSED"):
        client.snapshot()


@pytest.mark.parametrize("other_consumer", [False, True])
def test_cancelled_service_start_never_publishes_its_token_or_stops_another_consumer(tmp_path, other_consumer):
    paths = {"work": tmp_path}
    state = {"pid": 101, "process_start": "service", "running": False}
    stopped, cancelled = [], threading.Event()
    def start():
        state["running"] = True
        return dict(state)
    def stop():
        stopped.append(True)
        state["running"] = False
    status = lambda: dict(state)
    existing = ros_service_demand.acquire(paths, status, start, stop) if other_consumer else None
    def cancelled_start():
        result = start()
        cancelled.set()
        return result
    with pytest.raises(RuntimeError, match="revoked"):
        ros_service_demand.acquire(paths, status, cancelled_start, stop, cancelled=cancelled.is_set)
    if existing:
        import json
        saved = json.loads((tmp_path/"demand.json").read_text())
        assert list(saved["consumers"]) == [existing["token"]]
        assert state["running"] and not stopped
        ros_service_demand.release(paths, existing, status, stop)
        assert stopped == [True]
    else:
        assert not (tmp_path/"demand.json").exists()
        assert not state["running"] and stopped == [True]
