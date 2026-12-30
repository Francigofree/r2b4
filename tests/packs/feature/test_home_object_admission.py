"""HOME target loss during preparation stays an owner-verified ordinary outcome."""
import asyncio
import time

import pytest

from tests.packs.feature.test_home_life import HomeBackend, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_skill_audio import audio_stack


def assert_no_visit_or_navigation(owner, backend, run_id):
    assert not any(action == "v3.command.navigate" for action, _ in backend.calls)
    assert not owner.world.read("object:chair-1:tracker", "home_visit").observation
    attempts = owner.world.read("home:run:"+run_id, "visits").to_jsonable()["value"]["attempts"]
    assert len(attempts) == 1 and attempts[0]["status"] != "COMPLETED"


@pytest.mark.parametrize("loss_at", ["admission", "active"])
def test_home_target_expiring_recovers_after_verified_stop(tmp_path, monkeypatch, loss_at):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                factory = owner.behaviors._factories["navigate_object"]
                def expired_target():
                    backend.empty_scene = True
                    time.sleep(.35)  # Original range expires while the native pose stays fresh.
                    return factory()
                if loss_at == "admission":
                    monkeypatch.setitem(owner.behaviors._factories, "navigate_object", expired_target)
                else:
                    execute = backend.execute
                    def lose_active_target(action, **parameters):
                        result = execute(action, **parameters)
                        if action == "v3.command.navigate":
                            backend.empty_scene = True
                            time.sleep(.35)
                        return result
                    monkeypatch.setattr(backend, "execute", lose_active_target)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", duration_s=5, activity_s=10, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=9)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    events = [e.to_jsonable() for e in owner.brain.history()]
                    blocked = next(e for e in events if e["kind"] == "LIFE_ACTIVITY_BLOCKED")
                    assert blocked["reason"] == "OBJECT_TARGET_UNAVAILABLE"
                    assert blocked["life"]["activity"]["outcome"]["stop_evidence"]["safety_reason"] == "NOT_ACTIVE"
                    assert any(e["kind"] == "LIFE_SENSOR_OBSERVED" and e["measurement_time_ns"] > blocked["measurement_time_ns"]
                               for e in events)
                    if loss_at == "admission":
                        assert_no_visit_or_navigation(owner, backend, run["run_id"])
                    else:
                        assert sum(action == "v3.command.navigate" for action, _ in backend.calls) == 1
                        assert not owner.world.read("object:chair-1:tracker", "home_visit").observation
                        attempts = owner.world.read("home:run:"+run["run_id"], "visits").to_jsonable()["value"]["attempts"]
                        assert len(attempts) == 1 and attempts[0]["status"] == "BLOCKED"
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("delayed_yield, invalid_stop, fenced_start", [
    (False, False, False), (True, False, False), (False, True, False), (False, False, True)])
def test_home_target_lost_before_dispatch_revises_without_worker_motion_rights(tmp_path, monkeypatch, delayed_yield, invalid_stop, fenced_start):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                execute = backend.execute
                def lose_target_during_preparation(action, **parameters):
                    life = (owner.brain.snapshot()["primary_goal"] or {}).get("life") or {}
                    if (not fenced_start and action == "motion.prepare" and parameters.get("navigation")
                            and (life.get("activity") or {}).get("skill") == "approach_object"):
                        backend.empty_scene = True
                        time.sleep(.35)
                    return execute(action, **parameters)
                monkeypatch.setattr(backend, "execute", lose_target_during_preparation)
                read = backend.read
                def stop_without_zero(resource):
                    result = read(resource)
                    if invalid_stop and resource == "v3.status" and backend.empty_scene:
                        result["left_output"] = .1
                    return result
                monkeypatch.setattr(backend, "read", stop_without_zero)
                dispatch = owner.dispatch
                delayed = []
                fenced = []
                def delayed_reply(request):
                    if (fenced_start and request.get("action") == "behavior.start"
                            and request.get("parameters", {}).get("name") == "navigate_object"):
                        backend.empty_scene = True
                        time.sleep(.8)  # Source expires while this unadmitted physical request is in flight.
                        try:
                            return dispatch(request)
                        except RuntimeError as exc:
                            fenced.append(str(exc))
                            raise
                    result = dispatch(request)
                    if ((delayed_yield or fenced_start) and request.get("action") == "brain.life.review"
                            and result.get("before_dispatch") is True):
                        delayed.append(time.monotonic_ns())
                        # The real approach child's 3 s localization wait expires
                        # while this already-authoritative YIELD receipt is in flight.
                        time.sleep(3.6 if delayed_yield else .9)
                    return result
                monkeypatch.setattr(owner, "dispatch", delayed_reply)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", duration_s=8 if delayed_yield or invalid_stop else 5,
                                              activity_s=10, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=12)
                    result = await sdk.skill.status(run["run_id"])
                    events = [e.to_jsonable() for e in owner.brain.history()]
                    if invalid_stop:
                        assert result["state"] == "FAILED" and "PLACE_LOCALIZATION_TIMEOUT" in result["error"], result
                        assert not any(e["kind"] == "LIFE_YIELD_REQUESTED"
                            and e["life"]["yield_request"].get("before_dispatch") for e in events)
                        assert not any(action == "v3.command.navigate" for action, _ in backend.calls)
                        assert not owner.world.read("home:run:"+run["run_id"], "visits").observation
                        return
                    assert result["state"] == "SUCCEEDED", result
                    requested = next(e for e in events if e["kind"] == "LIFE_YIELD_REQUESTED"
                                     and e["life"]["yield_request"].get("before_dispatch"))
                    interrupted = next(e for e in events if e["kind"] == "LIFE_ACTIVITY_INTERRUPTED"
                                       and e["life"]["activity"]["outcome"].get("before_dispatch"))
                    assert requested["reason"] == "TARGET_KNOWLEDGE_CHANGED"
                    outcome = interrupted["life"]["activity"]["outcome"]
                    assert outcome["reason"] == "NOT_DISPATCHED" and outcome["behavior_id"] is None
                    assert outcome["stop_evidence"]["safety_reason"] == "NOT_ACTIVE"
                    assert outcome["stop_evidence"]["monotonic_ns"] >= requested["measurement_time_ns"]
                    if delayed_yield:
                        assert len(delayed) == 1
                        assert interrupted["measurement_time_ns"]-requested["measurement_time_ns"] >= 3_600_000_000
                    if fenced_start:
                        assert fenced == ["LIFE_ACTIVITY_REQUEST_REVOKED"]
                    assert_no_visit_or_navigation(owner, backend, run["run_id"])
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
