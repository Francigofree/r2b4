"""Missing passive status never becomes a new HOME motion admission."""
import asyncio
import json
import time

import pytest

from tests.packs.feature.test_home_life import HomeBackend, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually


@pytest.mark.parametrize("after_gap", ["fresh", "generation", "stop"])
def test_home_running_status_gap_preserves_mission_without_replanning(tmp_path, monkeypatch, after_gap):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            backend.empty_scene = True
            missing = False
            generation_changed = False
            reads = []
            read = backend.read

            def unavailable(resource):
                if resource == "v3.status" and missing:
                    reads.append(time.monotonic_ns())
                    raise RuntimeError("resource unavailable: v3.status: NO_LIVE_RUNTIME_STATUS")
                result = read(resource)
                if resource == "v3.status" and generation_changed:
                    result["estimate"]["localization_quality"]["generation"] += 1
                return result

            monkeypatch.setattr(backend, "read", unavailable)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=3, activity_s=10,
                                         announce=False, return_to_start=False)
                await eventually(lambda: owner.behaviors.snapshot().execution_started_ns is not None, timeout=5)
                identity = owner.behaviors.snapshot().behavior_id
                commands = list(backend.calls)
                missing = True
                await asyncio.sleep(.8)
                assert owner.skills.active
                assert owner.behaviors.snapshot().behavior_id == identity
                assert backend.calls == commands
                assert not any(e.kind == "LIFE_YIELD_REQUESTED" for e in owner.brain.history())
                if after_gap == "stop":
                    await sdk.stop()
                generation_changed = after_gap == "generation"
                missing = False
                await eventually(lambda: not owner.skills.active, timeout=6)
                result = await sdk.skill.status(run["run_id"])
                if after_gap == "fresh":
                    assert result["state"] == "SUCCEEDED", result
                    assert sum(a == "v3.command.explore" for a, _ in backend.calls) == 1
                elif after_gap == "generation":
                    assert result["state"] == "FAILED" and "LIFE_RUNTIME_GENERATION_CHANGED" in result["error"], result
                else:
                    assert result["state"] == "CANCELLED", result
                assert reads and not backend.active
                assert not owner.object_observation._sessions and not owner.measurements.handles
                assert not any(a == "v3.command.navigate" for a, _ in backend.calls)
            finally:
                missing = False
                done.set()
                await polling
    asyncio.run(scenario())
    records = [json.loads(line) for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines()]
    assert any(row["kind"] == "life_status_gap" and row["value"]["action"] == "brain.life.review" for row in records)
    if after_gap == "fresh":
        from tools.golden_life import replay_policy
        assert replay_policy(records)["verdict"] == "MATCH"


def test_home_missing_initial_status_times_out_without_dispatch(tmp_path, monkeypatch):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            read = backend.read
            def unavailable(resource):
                if resource == "v3.status":
                    raise RuntimeError("resource unavailable: v3.status: NO_LIVE_RUNTIME_STATUS")
                return read(resource)
            monkeypatch.setattr(backend, "read", unavailable)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=10, announce=False)
                await eventually(lambda: not owner.skills.active, timeout=6)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "FAILED" and "LIFE_STATUS_WAIT_TIMEOUT" in result["error"], result
                assert not any(a in {"v3.command.explore", "v3.command.navigate"} for a, _ in backend.calls)
                assert not any(e.kind == "LIFE_ACTIVITY_SELECTED" for e in owner.brain.history())
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_home_ready_waits_for_new_status_before_capturing_origin(tmp_path, monkeypatch):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            backend.empty_scene = True
            read = backend.read
            gap_end = None
            def unavailable(resource):
                nonlocal gap_end
                if resource == "v3.status":
                    life = (owner.brain.snapshot().get("primary_goal") or {}).get("life") or {}
                    if gap_end is None and life.get("sensor_evidence") and life.get("autonomous_started_ns") is None:
                        gap_end = time.monotonic_ns()+800_000_000
                    if gap_end is not None and time.monotonic_ns() < gap_end:
                        raise RuntimeError("resource unavailable: v3.status: NO_LIVE_RUNTIME_STATUS")
                return read(resource)
            monkeypatch.setattr(backend, "read", unavailable)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=.5, announce=False, return_to_start=False)
                await eventually(lambda: gap_end is not None)
                await asyncio.sleep(.2)
                goal = owner.brain.snapshot()["primary_goal"]
                assert goal["origin"] is None and goal["life"].get("autonomous_started_ns") is None
                assert not backend.calls
                await eventually(lambda: not owner.skills.active, timeout=5)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                assert result["result"]["origin"]["measurement_time_ns"] >= gap_end
                assert not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_timed_cruise_delayed_state_reply_does_not_restart_or_extend_motion(tmp_path, monkeypatch):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            read = owner.read
            delayed = []
            def delayed_state(resource):
                if resource == "behavior.state" and not delayed:
                    delayed.append(time.monotonic_ns())
                    time.sleep(2.2)
                return read(resource)
            monkeypatch.setattr(owner, "read", delayed_state)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("room_cruise", duration_s=3)
                await eventually(lambda: not owner.skills.active, timeout=7)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                assert delayed and sum(a == "v3.command.explore" for a, _ in backend.calls) == 1
                returned = result["result"]
                assert 3 <= (returned["measurement_time_ns"]-returned["execution_started_ns"])/1e9 < 3.5
                assert not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
