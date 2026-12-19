"""Public measurement sessions use the native producer without a Motion Core."""
import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
import threading
import time

import pytest

from test_native_peripheral_lifecycle import service, eventually
from test_robot_skill_sdk import FakeCanonicalOwner, finished
from r2b4_hardware.peripheral_client import NativePeripheralClient
from r2b4_orchestration.measurements import MeasurementInterfaceAdapter, measurement_snapshot
from r2b4_orchestration.robot_runtime import PublicRobotRuntime, serve
from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from v3.robot_interface import RobotInterface


@asynccontextmanager
async def host(root):
    adapter = MeasurementInterfaceAdapter(root, environment="offline",
        client_factory=lambda path, **kw: NativePeripheralClient(path, launch=False, **kw))
    backend = FakeCanonicalOwner(root)
    interface = RobotInterface(root, controller=backend, adapters=(backend, adapter), upper_runtime=False)
    socket_path = root / "robot.sock"
    runtime = PublicRobotRuntime(interface, root=root, socket_path=socket_path)
    stop = threading.Event()
    thread = threading.Thread(target=lambda: serve(root, socket_path, runtime=runtime, stop_event=stop))
    thread.start()
    sdk = AsyncRobotSDK(socket_path, root=root)
    try:
        await asyncio.to_thread(eventually, socket_path.exists)
        yield runtime, backend, sdk, adapter
    finally:
        await sdk.close()
        stop.set()
        await asyncio.to_thread(thread.join, 3)
        assert not thread.is_alive()


def test_sdk_measurement_consumers_keep_original_time_and_survive_motion_detach(service):
    root, pipe, server = service
    async def scenario():
        async with host(root) as (runtime, backend, sdk, adapter):
            async with sdk.measurements() as first, sdk.measurements() as second:
                await asyncio.sleep(.1)
                a = await first.snapshot()
                assert a["config_id"] == "native-config"
                assert a["devices"] and all(row["state"] == "FRESH" for row in a["devices"])
                pose = next(row for row in a["devices"] if row["kind"] == "local_odometry")
                assert pose["generation"] == 7 and pose["frame_id"] == "R2B4_ODOM_LOCAL"
                assert "mcu_permit" not in str(a) and "left_count" not in str(a)
                motion = NativePeripheralClient(root, motion=True, launch=False)
                motion.close()
                await asyncio.to_thread(eventually, lambda: server.motion_client is None)
                await first.close()
                await asyncio.sleep(.05)
                b = await second.snapshot()
                assert b["generation"] == a["generation"]
                assert b["devices"][0]["sequence"] > a["devices"][0]["sequence"]
                assert not backend.calls and not pipe.drive.writes and not pipe.localization.closed
    asyncio.run(scenario())


def test_measurement_duplicate_stays_same_and_stale_or_failure_is_explicit(service):
    root, pipe, server = service
    client = NativePeripheralClient(root, motion=False, launch=False)
    try:
        eventually(lambda: len(client._latest) == 4)
        now = time.monotonic_ns()
        first = measurement_snapshot(client, now)
        same = measurement_snapshot(client, now)
        assert first == same  # No SDK-created sample or re-stamping.
        stale = measurement_snapshot(client, now + 1_000_000_000)
        assert all(row["state"] == "STALE" and not row["valid"] for row in stale["devices"])
        client._error = "INJECTED_TRANSPORT_FAILURE"
        failed = measurement_snapshot(client, now)
        assert failed["state"] == "FAILED" and all(row["state"] == "FAILED" for row in failed["devices"])
    finally:
        client.close()


def test_real_worker_subskills_share_invocation_and_release_only_their_measurement_session(service):
    root, pipe, server = service
    async def scenario():
        async with host(root) as (runtime, backend, sdk, adapter):
            for name in ("system_validation", "validate_sensors", "validate_localization", "validate_lifecycle"):
                source = (Path(__file__).resolve().parents[3] / "robot_skills" / (name + ".py")).read_text()
                await sdk.skill.create(name, source)
            async with sdk.measurements() as observer:
                started = await sdk.skill.run("system_validation", components=["sensors", "localization", "lifecycle"])
                terminal = await finished(runtime, sdk, started["run_id"])
                assert terminal["state"] == "SUCCEEDED" and not terminal.get("callback_error"), terminal
                assert terminal["result"]["verdict"] == "INCONCLUSIVE"
                assert all(row["binding"]["invocation_id"] == started["run_id"]
                           for row in terminal["result"]["components"])
                lifecycle = next(row for row in terminal["result"]["components"] if row["component"] == "lifecycle")
                assert {row["check"]: row["verdict"] for row in lifecycle["cases"]} == {
                    "lifecycle.consumer_release": "PASS", "lifecycle.reattach_continuity": "PASS",
                    "lifecycle.blocked_observer_release": "INCONCLUSIVE"}, lifecycle
                assert len(adapter._sessions) == 1
                assert (await observer.snapshot())["state"] == "AVAILABLE"
                assert not backend.calls and server.motion_client is None
    asyncio.run(scenario())


def test_revoke_during_slow_measurement_attach_closes_the_late_client(tmp_path):
    entered, release = threading.Event(), threading.Event()
    closed = []
    def factory(*args, **kwargs):
        assert kwargs == {"motion": False}
        entered.set()
        assert release.wait(2)
        return type("Client", (), {"close": lambda self: closed.append(True)})()
    adapter = MeasurementInterfaceAdapter(tmp_path, client_factory=factory)
    errors = []
    def open_session():
        try:
            adapter.call("measurements.open", {}, "revoked")
        except RuntimeError as exc:
            errors.append(str(exc))
    thread = threading.Thread(target=open_session)
    thread.start()
    try:
        assert entered.wait(1)
        adapter.close_invocation("revoked")
        release.set()
        thread.join(2)
        assert errors == ["MEASUREMENT_SESSION_REVOKED"] and closed == [True]
        assert not adapter._sessions
    finally:
        release.set()
        thread.join(2)


def test_host_exit_does_not_wait_for_blocked_passive_state_storage(tmp_path):
    async def scenario():
        entered, release = threading.Event(), threading.Event()
        try:
            async with host(tmp_path) as (runtime, backend, sdk, adapter):
                def blocked_persist(**kwargs):
                    entered.set()
                    assert release.wait(5)
                    return True
                runtime._persist = blocked_persist
                runtime._storage_pending = True
                runtime._flush_evidence()
                assert await asyncio.to_thread(entered.wait, 1)
            # The actual serve loop has closed and released its socket/lock.
            assert not (tmp_path / "robot.sock").exists()
        finally:
            release.set()
    asyncio.run(scenario())
