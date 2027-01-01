"""Public host source replacement, using the production socket/worker boundary."""
import asyncio
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.host_lifecycle import LoadedSources, RESTART_EXIT
from r2b4_orchestration.robot_runtime import PublicRobotRuntime, PublicRobotClient, serve
from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from v3.robot_interface import RobotInterface
from tests.packs.feature.test_robot_skill_sdk import eventually, WAITING_SOURCE
from tests.packs.feature.test_skill_runtime_lifecycle import RuntimeOwner


class RestartBackend(RuntimeOwner):
    def operator_transition(self, **budget):
        return super().operator_transition()


class SourceWatch:
    def __init__(self):
        self.edited = threading.Event()

    def changed(self):
        return ["r2b4_orchestration/life_policy.py"] if self.edited.is_set() else []


@contextmanager
def service(root, watcher):
    backend = RestartBackend(root)
    interface = RobotInterface(project_root=root, controller=backend, adapters=(backend,), upper_runtime=False)
    path = root / "robot.sock"
    owner = PublicRobotRuntime(interface, root=root, socket_path=path, slam_status_reader=lambda root: {})
    stop, result = threading.Event(), []
    thread = threading.Thread(target=lambda: result.append(serve(root, path, runtime=owner,
        stop_event=stop, source_watcher=watcher)), daemon=True)
    thread.start()
    deadline = time.monotonic()+3
    while not path.exists():
        if time.monotonic() > deadline:
            raise AssertionError("service did not bind")
        time.sleep(.01)
    try:
        yield owner, backend, PublicRobotClient(root, socket_path=path, timeout_s=3), result, thread
    finally:
        stop.set()
        thread.join(timeout=3)
        assert not thread.is_alive()


def test_loaded_revision_never_accepts_an_edit_as_the_loaded_source(tmp_path, monkeypatch):
    path = tmp_path / "r2b4_orchestration" / "sample.py"
    path.parent.mkdir()
    path.write_text("loaded = True\n")
    loaded = hashlib.sha256(path.read_bytes()).hexdigest()
    module = SimpleNamespace(__file__=str(path), LIFE_SOURCE_HASH=loaded)
    monkeypatch.setitem(sys.modules, "r2b4_orchestration.sample", module)
    path.write_text("loaded = False\n")  # The owner predates watcher composition.
    watcher = LoadedSources(tmp_path)
    assert watcher.changed() == ["r2b4_orchestration/sample.py"]
    assert watcher.changed() == ["r2b4_orchestration/sample.py"]


def test_idle_source_change_checkpoints_memory_and_closes_without_rearming(tmp_path):
    watcher = SourceWatch()
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        client.request("execute", action="world.observe", parameters={"entity_id": "home:remembered",
            "attribute": "note", "value": {"text": "megőrzött"}, "domain": "task_experience", "measurement_time_ns": time.monotonic_ns(),
            "confidence": 1., "source": "test.home"})
        watcher.edited.set()
        thread.join(timeout=4)
        assert result == [RESTART_EXIT]
        state = json.loads((tmp_path / "runtime/public_world/state.json").read_text())
        assert "megőrzött" in json.dumps(state, ensure_ascii=False)
        assert not backend.calls and backend.runtime_starts == 0
        assert not owner.skills.active and owner.brain.restart_idle()


def test_source_change_waits_for_the_active_worker_and_its_cleanup(tmp_path):
    async def scenario():
        watcher = SourceWatch()
        with service(tmp_path, watcher) as (owner, backend, client, result, thread):
            sdk = AsyncRobotSDK(client.socket_path, root=tmp_path, timeout_s=3)
            await sdk.skill.create("wait_locally", WAITING_SOURCE)
            run = await sdk.skill.run("wait_locally")
            await eventually(lambda: owner.skills.status(run["run_id"])["state"] == "RUNNING")
            watcher.edited.set()
            await eventually(lambda: owner.host_lifecycle["state"] == "RESTART_PENDING")
            assert owner.skills.accepts(run["run_id"]) and not result
            await sdk.skill.stop(run["run_id"])
            await asyncio.to_thread(thread.join, 4)
            assert result == [RESTART_EXIT]
            assert not backend.calls and not owner.skills.active
            await sdk.close()
    asyncio.run(scenario())


def test_restart_keeps_stop_available_while_checkpoint_waits(tmp_path, monkeypatch):
    watcher = SourceWatch()
    entered, release = threading.Event(), threading.Event()
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        persist = owner._persist
        def checkpoint(*, force=False):
            if force:
                entered.set()
                assert release.wait(3)
            return persist(force=force)
        monkeypatch.setattr(owner, "_persist", checkpoint)
        watcher.edited.set()
        try:
            assert entered.wait(5), owner.host_lifecycle
            client.preempt("USER_STOP_DURING_RESTART")
            assert backend.stop_seen.is_set() and not result
        finally:
            release.set()
        thread.join(timeout=4)
        assert result == [RESTART_EXIT]
        assert not backend.calls


def test_failed_checkpoint_keeps_the_old_owner_and_reports_the_error(tmp_path, monkeypatch):
    watcher = SourceWatch()
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        monkeypatch.setattr(owner, "_persist", lambda **kwargs: False)
        watcher.edited.set()
        deadline = time.monotonic()+5
        while owner.host_lifecycle.get("error") is None and time.monotonic()<deadline:
            time.sleep(.01)
        assert owner.host_lifecycle["error"] == "PUBLIC_HOST_RESTART_MEMORY_NOT_DURABLE", owner.host_lifecycle
        assert not result and thread.is_alive() and not backend.calls


@pytest.mark.parametrize("consumer", ["objects", "measurements", "observation", "audio"])
def test_restart_does_not_release_an_active_public_consumer(tmp_path, consumer, monkeypatch):
    backend = RestartBackend(tmp_path)
    interface = RobotInterface(project_root=tmp_path, controller=backend, adapters=(backend,), upper_runtime=False)
    owner = PublicRobotRuntime(interface, root=tmp_path)
    try:
        with monkeypatch.context() as patch:
            if consumer == "objects":
                patch.setattr(owner, "object_observation", SimpleNamespace(active=True))
            elif consumer == "measurements":
                patch.setattr(owner, "measurements", SimpleNamespace(active=True))
            elif consumer == "observation":
                patch.setattr(owner, "skill_observation", SimpleNamespace(active=True))
            else:
                patch.setattr(owner, "hri_audio", SimpleNamespace(state=lambda: {"available": True, "busy": True}))
            assert not owner.restart_idle()
            assert not backend.calls
    finally:
        owner.close()


def test_pending_goal_defers_restart_until_explicit_cancellation(tmp_path):
    watcher = SourceWatch()
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        pending = client.request("execute", action="brain.submit", parameters={"text": "Függő feladat"})
        watcher.edited.set()
        deadline = time.monotonic()+3
        while owner.host_lifecycle["state"] != "RESTART_PENDING" and time.monotonic()<deadline:
            time.sleep(.01)
        assert owner.host_lifecycle["state"] == "RESTART_PENDING" and not result
        client.preempt("USER_CANCEL_PENDING")
        thread.join(timeout=4)
        assert result == [RESTART_EXIT] and not backend.calls
        assert owner.brain.goal(pending["goal_id"])["lifecycle"] == "CANCELLED"


@pytest.mark.parametrize("consumer", ["sync", "async"])
@pytest.mark.parametrize("receipt", ["restart", "application_error", "lost_reply"])
def test_only_an_explicit_predispatch_restart_receipt_allows_request_retry(tmp_path, consumer, receipt):
    import socket
    from r2b4_orchestration.robot_protocol import SCHEMA
    endpoint = tmp_path / "receipt.sock"
    ready = threading.Event()
    requests, executions = [], []
    def respond():
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
            server.bind(str(endpoint))
            server.listen(2)
            server.settimeout(3)
            ready.set()
            for i in range(2 if receipt == "restart" else 1):
                conn, _ = server.accept()
                with conn:
                    with conn.makefile("rb") as reader:
                        request = json.loads(reader.readline())
                    requests.append(request)
                    if receipt == "lost_reply":
                        executions.append(request)
                        return  # The operation could have executed; no retry is safe.
                    if i == 0:
                        response = {"error": "RuntimeError:" + ("PUBLIC_HOST_RESTARTING" if receipt == "restart" else "FAILED")}
                    else:
                        executions.append(request)
                        response = {"result": {"status": "COMPLETED"}}
                    conn.sendall((json.dumps({"schema": SCHEMA, **response})+"\n").encode())
    server = threading.Thread(target=respond, daemon=True)
    server.start()
    assert ready.wait(2)
    def request_sync():
        return PublicRobotClient(tmp_path, socket_path=endpoint, timeout_s=2).request(
            "execute", launch=False, action="test.mutate", parameters={"id": "once"})
    async def request_async():
        sdk = AsyncRobotSDK(endpoint, root=tmp_path, timeout_s=2)
        return await sdk.call("test.mutate", id="once")
    request = request_sync if consumer == "sync" else lambda: asyncio.run(request_async())
    try:
        if receipt == "restart":
            assert request() == {"status": "COMPLETED"}
            assert len(requests) == 2 and requests[0] == requests[1] and len(executions) == 1
        else:
            with pytest.raises((RuntimeError, ValueError)):
                request()
            assert len(requests) == 1
    finally:
        server.join(timeout=3)
        assert not server.is_alive()


def test_independent_motion_starting_during_checkpoint_defers_host_close(tmp_path, monkeypatch):
    watcher = SourceWatch()
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        persist = owner._persist
        def checkpoint(*, force=False):
            saved = persist(force=force)
            if force:
                backend.runtime_pid, backend.active = 9000, True
            return saved
        monkeypatch.setattr(owner, "_persist", checkpoint)
        watcher.edited.set()
        deadline = time.monotonic()+3
        while owner.host_lifecycle.get("error") is None and time.monotonic()<deadline:
            time.sleep(.01)
        assert owner.host_lifecycle["error"] == "PUBLIC_HOST_RESTART_NOT_IDLE"
        assert backend.active and not backend.stop_seen.is_set()
        assert thread.is_alive() and not result
        watcher.edited.clear()
        backend.runtime_pid, backend.active = None, False


def test_failed_close_never_reopens_a_partially_closed_owner_or_claims_restart(tmp_path, monkeypatch):
    watcher = SourceWatch()
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        close = owner.close
        attempts = []
        def close_once_fails():
            attempts.append(True)
            if len(attempts) == 1:
                raise RuntimeError("CONTROLLED_CLEANUP_FAILURE")
            close()
        monkeypatch.setattr(owner, "close", close_once_fails)
        watcher.edited.set()
        thread.join(timeout=4)
        assert result == [0]  # No RESTART_EXIT / exec after failed cleanup.
        assert owner.host_lifecycle["state"] == "RESTART_FAILED"
        assert owner.host_lifecycle["error"] == "CONTROLLED_CLEANUP_FAILURE"
        assert len(attempts) == 2 and not backend.calls


def test_slow_source_observation_cannot_exclude_priority_stop(tmp_path):
    entered, release = threading.Event(), threading.Event()
    class BlockingWatch:
        def changed(self):
            entered.set()
            release.wait(3)
            return []
    with service(tmp_path, BlockingWatch()) as (owner, backend, client, result, thread):
        try:
            assert entered.wait(2)
            client.preempt("USER_STOP_DURING_SOURCE_IO")
            assert backend.stop_seen.is_set() and not result
        finally:
            release.set()


def test_frequent_state_reads_cannot_starve_an_idle_source_replacement(tmp_path):
    watcher = SourceWatch()
    done = threading.Event()
    reads = []
    with service(tmp_path, watcher) as (owner, backend, client, result, thread):
        def observe():
            observer = PublicRobotClient(tmp_path, socket_path=client.socket_path, timeout_s=.3)
            while not done.is_set():
                try:
                    state = observer.request("read", resource="host.state", launch=False)
                    if state:
                        reads.append(state)
                except (OSError, RuntimeError):
                    pass  # The bounded client may see the explicit replacement gap.
                done.wait(.01)
        consumer = threading.Thread(target=observe, daemon=True)
        consumer.start()
        try:
            deadline = time.monotonic()+2
            while len(reads)<3 and time.monotonic()<deadline:
                time.sleep(.01)
            assert len(reads)>=3
            watcher.edited.set()
            thread.join(timeout=4)
            assert result == [RESTART_EXIT] and not backend.calls
        finally:
            done.set()
            consumer.join(timeout=1)
            assert not consumer.is_alive()


@pytest.mark.parametrize("outcome", [0, RESTART_EXIT])
def test_only_successful_retirement_launches_a_fresh_owner_process(tmp_path, monkeypatch, outcome):
    from r2b4_orchestration import robot_runtime
    launches = []
    monkeypatch.setattr(robot_runtime, "serve", lambda *args, **kwargs: outcome)
    monkeypatch.setattr(robot_runtime.subprocess, "Popen", lambda command, **kwargs: launches.append((command, kwargs)))
    assert robot_runtime.main(["--root", str(tmp_path)]) == 0
    assert len(launches) == (1 if outcome == RESTART_EXIT else 0)
    if launches:
        command, options = launches[0]
        assert "r2b4_orchestration.robot_runtime" in command and str(tmp_path) in command
        assert options["start_new_session"] is True
