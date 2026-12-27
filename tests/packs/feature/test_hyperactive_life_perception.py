"""Concurrent perception reaches existing memory without owning navigation."""
import asyncio
import json
import threading
import time

import pytest

from tests.packs.feature.test_hyperactive_life import LifeBackend, configure, poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from r2b4_orchestration.world_model import PublicWorldModel


class SceneClient:
    def __init__(self, backend):
        self.backend = backend
        self.closed = False
        self.samples = []
        self.fail = False
        self.block = False
        self.entered, self.finish = threading.Event(), threading.Event()

    def snapshot(self):
        if self.fail:
            raise RuntimeError("CAMERA_OWNER_FAILED")
        if self.block:
            self.entered.set()
            assert self.finish.wait(3)
        now = time.monotonic_ns()
        identifier = "late" if self.block else "moving" if self.backend.active else "idle"
        state = dict(schema="R2B4_OBJECT_STATE_V1", running=True, error=None,
            observed_monotonic_ns=now, frame_id="R2B4_ODOM_LOCAL",
            tracker_generation="tracker", vision_generation="camera",
            odometry_epoch=dict(bridge_generation=1, source_session_id=2, source_pid=1123, odom_generation=1),
            objects=[dict(object_id=identifier+":tracker", label="chair", confidence=.9,
                image_measurement_ns=now-20_000_000, range_measurement_ns=now-20_000_000,
                range_scan_ns=now-50_000_000, range_status="FRESH", range_valid_until_ns=now+250_000_000,
                position_odom_m=[2., 0.])])
        self.samples.append((self.backend.active, state))
        return state

    def close(self):
        self.closed = True


def install_scene(owner, backend):
    clients = []
    def factory():
        client = SceneClient(backend)
        clients.append(client)
        return client
    owner.object_observation.client_factory = factory
    return clients


def test_perception_and_durable_memory_progress_while_cruise_is_active(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            clients = install_scene(owner, backend)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=2.2, activity_s=1, announce=False)
                await eventually(lambda: backend.active and clients and any(active for active, _ in clients[0].samples))
                count = len(backend.calls)
                saved = await sdk.call("world.save")
                assert saved["durability"] == "SAVED"
                assert backend.active and len(backend.calls) == count
                persisted = json.loads((tmp_path/"runtime/public_world/state.json").read_text())
                restored = PublicWorldModel.from_state(persisted, clock_ns=time.monotonic_ns, clock_epoch="new-boot")
                fact = restored.read("object:moving:tracker", "location").observation
                assert fact is not None and fact.value["motion_authority"] is False
                assert fact.clock_epoch != restored.clock_epoch
                assert fact.measurement_time_ns in [state["objects"][0]["range_scan_ns"]
                    for active, state in clients[0].samples if active]
                await eventually(lambda: not owner.skills.active)
                assert (await sdk.skill.status(run["run_id"]))["state"] == "SUCCEEDED"
                assert clients[0].closed and not backend.active
                observed = [e.to_jsonable() for e in owner.brain.history() if e.kind == "LIFE_ENVIRONMENT_OBSERVED"]
                assert any(e["life"]["environment"]["fresh_object_ids"] == ["moving:tracker"] for e in observed)
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    rows = [json.loads(line) for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines()]
    assert any(r["kind"] == "life_perception" and r["value"].get("snapshot", {}).get("objects") for r in rows)


def test_stop_during_background_read_preserves_an_independent_observer(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            clients = install_scene(owner, backend)
            independent = await sdk.call("objects.open")
            await sdk.call("objects.snapshot", **independent)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", activity_s=5, announce=False)
                await eventually(lambda: backend.active and len(clients) == 2)
                clients[1].block = True
                await eventually(clients[1].entered.is_set)
                started = time.monotonic()
                await sdk.stop()
                assert time.monotonic()-started < 1
                await eventually(lambda: not owner.skills.active)
                assert (await sdk.skill.status(run["run_id"]))["state"] == "CANCELLED"
                assert clients[1].closed and not clients[0].closed and not backend.active
                assert (await sdk.call("objects.snapshot", **independent))["running"]
                calls = len(backend.calls)
                clients[1].finish.set()
                await asyncio.sleep(.1)
                assert len(backend.calls) == calls
                assert owner.world.read("object:late:tracker", "location").observation is None
                await sdk.call("objects.close", **independent)
                assert clients[0].closed
            finally:
                if len(clients) > 1:
                    clients[1].finish.set()
                done.set()
                await polling
    asyncio.run(scenario())


def test_perception_failure_is_explicit_and_does_not_revoke_healthy_cruise(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            clients = install_scene(owner, backend)
            factory = owner.object_observation.client_factory
            def failing():
                client = factory()
                client.fail = True
                return client
            owner.object_observation.client_factory = failing
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=1.2, activity_s=.15, announce=False)
                await eventually(lambda: backend.active)
                environment = owner.brain.snapshot()["primary_goal"]["life"]["environment"]
                assert environment["state"] == "DEGRADED" and "CAMERA_OWNER_FAILED" in environment["error"]
                await eventually(lambda: not owner.skills.active)
                assert (await sdk.skill.status(run["run_id"]))["state"] == "SUCCEEDED"
                assert clients[0].closed and not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_invalid_observation_option_fails_before_preparing_motion(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            install_scene(owner, backend)
            run = await sdk.skill.run("hyperactive_life", observe_environment="yes", announce=False)
            await eventually(lambda: not owner.skills.active)
            assert (await sdk.skill.status(run["run_id"]))["state"] == "FAILED"
            assert not backend.calls
    asyncio.run(scenario())


def test_transient_scene_failure_releases_only_own_demand_and_resumes_with_fresh_observations(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            clients = install_scene(owner, backend)
            factory = owner.object_observation.client_factory
            def initial_failure():
                client = factory()
                client.fail = len(clients) == 1
                return client
            owner.object_observation.client_factory = initial_failure
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=3.1, activity_s=.15, announce=False)
                await eventually(lambda: len(clients) >= 2 and clients[1].samples)
                assert clients[0].closed and not clients[1].closed
                states = [e.to_jsonable()["life"]["environment"] for e in owner.brain.history()
                          if e.kind == "LIFE_ENVIRONMENT_OBSERVED"]
                assert any(s["state"] == "DEGRADED" for s in states)
                assert states[-1]["state"] == "OBSERVING"
                await eventually(lambda: not owner.skills.active)
                assert (await sdk.skill.status(run["run_id"]))["state"] == "SUCCEEDED"
                assert all(c.closed for c in clients) and not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
