"""HOME binds observed objects to qualified map knowledge before approaching."""
import asyncio
import time

import pytest

from r2b4_orchestration.spatial_service import SpatialQuery
from tests.packs.feature.test_home_life import HomeBackend, HomeScene, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_skill_audio import audio_stack


@pytest.mark.parametrize("loss_at", ["preparation", "active", "replacement", "no_reobservation"])
def test_home_map_approach_survives_visual_loss_but_visit_requires_reobservation(tmp_path, monkeypatch, loss_at):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                backend.nav_duration = 1.1
                gap_until = 0

                class IntermittentScene(HomeScene):
                    def snapshot(self):
                        backend.empty_scene = time.monotonic() < gap_until
                        if loss_at == 'replacement' and gap_until and not backend.empty_scene:
                            backend.visual_new_source = True
                        state = super().snapshot()
                        if loss_at == 'replacement' and getattr(backend, 'visual_new_source', False):
                            for obj in state['objects']:
                                obj['object_id'] = 'chair-return:' + state['tracker_generation']
                        return state

                owner.object_observation.client_factory = lambda: IntermittentScene(backend)
                execute = backend.execute
                def lose_visual_target(action, **parameters):
                    nonlocal gap_until
                    life = (owner.brain.snapshot()["primary_goal"] or {}).get("life") or {}
                    if (not gap_until and (life.get("activity") or {}).get("skill") == "approach_object"
                            and (action == "motion.prepare" and parameters.get("navigation") if loss_at == "preparation"
                                 else action == "v3.command.navigate")):
                        gap_until = time.monotonic() + (30 if loss_at == "no_reobservation" else 1)
                        backend.empty_scene = True
                        time.sleep(.35)  # Original visual/range evidence expires without renewal.
                    return execute(action, **parameters)
                monkeypatch.setattr(backend, "execute", lose_visual_target)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    # Leave room for navigation, the visual gap and the real
                    # 1.2 s inspection interval before the work window closes.
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=12 if loss_at == "no_reobservation" else 8, activity_s=10, announce=False)
                    await eventually(lambda: backend.active and backend.empty_scene
                                     and backend.calls[-1][0] == "v3.command.navigate", timeout=4)
                    assert not owner.spatial_query(SpatialQuery(entity_id="object:chair-1:tracker", require_current=True)).entities
                    mapped = [fact for entity in owner.spatial_query(SpatialQuery(require_current=True, limit=64)).entities
                              for fact in entity.facts if fact.domain == "object_landmark"]
                    assert len(mapped) == 1 and mapped[0].value["navigation_scope"] == "RUN_MAP"
                    await eventually(lambda: not owner.skills.active, timeout=16)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    command, = [p for action, p in backend.calls if action == "v3.command.navigate"]
                    assert command["frame_id"] == "R2B4_BOOT_ROBOT_MAP"
                    assert command["expected_runtime_pid"] == 123 and command["capture"] is False
                    note = owner.world.read(next(f.entity_id for f in owner.world.snapshot().facts.values() if f.domain == "object_landmark"), "home_visit").observation
                    attempts = owner.world.read("skill:run:"+run["run_id"], "visits").to_jsonable()["value"]["attempts"]
                    assert len(attempts) == 1
                    if loss_at == "no_reobservation":
                        assert note is None and attempts[0]["status"] == "UNCONFIRMED"
                        assert result["result"]["visits_completed"] == 0
                    else:
                        assert note is not None and attempts[0]["status"] == "COMPLETED"
                        assert note.value["evidence"]["inspection"]["target_observed"] is True
                        assert note.value["evidence"]["approach"]["result"]["target"] == "LAST_KNOWN_STATIONARY_LOCATION"
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


def test_visit_context_gap_waits_boundedly_but_scope_change_invalidates_immediately():
    from copy import deepcopy
    from robot_skills.visit_object import Task
    from r2b4_orchestration.object_memory import visit_target_changed
    scope = dict(frame_id='R2B4_BOOT_ROBOT_MAP', map_id='slam:room', map_revision=None, runtime_pid=123)
    navigation = dict(entity_id='object_landmark:chair', x_m=2., y_m=0., validity_scope=scope,
        odometry_epoch={'source_session_id': 2}, clock_epoch='boot-a')
    target = dict(navigation_target=navigation)
    memory = dict(object_landmarks=[], object_context=dict(runtime_pid=123, clock_epoch='boot-a',
        current=True, complete=False, persistent_map=dict(map_id='slam:room', map_revision=None,
            mode='mapping', odometry_epoch=navigation['odometry_epoch'])))
    reason = visit_target_changed(target, memory)
    assert reason == 'TARGET_CONTEXT_UNAVAILABLE'
    assert Task.wait_for_context(reason, 0)
    assert not Task.wait_for_context(reason, 3_000_000_000)
    recovered = deepcopy(memory)
    recovered['object_context']['complete'] = True
    recovered['object_landmarks'] = [navigation]
    assert visit_target_changed(target, recovered) is None
    recovered['object_landmarks'][0] = dict(navigation, x_m=4.)
    assert visit_target_changed(target, recovered) == 'OBJECT_LOCATION_CHANGED'
    memory['object_context']['persistent_map']['odometry_epoch'] = {'source_session_id': 3}
    reason = visit_target_changed(target, memory)
    assert reason == 'TARGET_KNOWLEDGE_CHANGED' and not Task.wait_for_context(reason, 0)


@pytest.mark.parametrize("problem", ["map", "session", "moved", "unlocalized"])
def test_home_map_change_or_moved_object_stops_without_a_visit(tmp_path, monkeypatch, problem):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                backend.nav_duration = 10
                changed = False
                slam_status = backend.slam_status
                def changed_map():
                    status = slam_status()
                    if changed:
                        if problem == "map":
                            status["bridge"]["map_id"] = "slam:"+"c"*32
                        elif problem == "session":
                            status["bridge"]["session_id"] = 3
                        elif problem == "unlocalized":
                            status["running"] = False
                    return status
                monkeypatch.setattr(backend, "slam_status", changed_map)

                class MovingScene(HomeScene):
                    def snapshot(self):
                        state = super().snapshot()
                        if changed and problem == "moved":
                            state["objects"][0]["position_odom_m"] = [4., 0.]
                        return state

                owner.object_observation.client_factory = lambda: MovingScene(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=4, activity_s=10, announce=False)
                    await eventually(lambda: any(action == "v3.command.navigate" for action, _ in backend.calls), timeout=3)
                    backend.stop_seen.clear()
                    changed = True
                    await eventually(lambda: not backend.active, timeout=2)
                    await eventually(lambda: not owner.skills.active, timeout=7)
                    assert not any(f.attribute == "home_visit" for f in owner.world.snapshot().facts.values())
                    assert sum(action == "v3.command.navigate" for action, _ in backend.calls) == 1
                    assert backend.stop_seen.is_set()
                    if problem == "moved":
                        # A withdrawn stationary target ends this attempt;
                        # native STOP permits HOME to continue its work window.
                        result = await sdk.skill.status(run["run_id"])
                        assert result["state"] == "SUCCEEDED", result
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
