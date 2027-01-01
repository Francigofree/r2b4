"""Inspection uses fresh source data and keeps its admitted historical result."""
import asyncio
from contextlib import asynccontextmanager
from types import SimpleNamespace

import pytest

from robot_skills import observe_objects
from r2b4_orchestration.brain_core import BrainCore
from r2b4_orchestration.life_execution import LifeExecution
from r2b4_orchestration.world_model import PublicWorldModel


def test_observation_waits_for_a_fresh_original_image(monkeypatch):
    now = 10_000_000_000
    monkeypatch.setattr(observe_objects, "time", SimpleNamespace(monotonic_ns=lambda: now))
    images = iter([now-2_000_000_000, now-20_000_000])
    seen = []

    class Objects:
        async def snapshot(self):
            stamp = next(images)
            seen.append(stamp)
            return dict(vision_generation=1, odometry_epoch={"generation": 1}, objects=[],
                        processed_image={"measurement_ns": stamp})

    @asynccontextmanager
    async def objects():
        yield Objects()

    result = asyncio.run(observe_objects.run(SimpleNamespace(objects=objects), after_ns=1))
    assert len(seen) == 2
    assert result["processed_image"]["measurement_ns"] == now-20_000_000


def test_targeted_inspection_waits_for_post_arrival_range_even_when_image_is_new(monkeypatch):
    now, boundary = 10_000_000_000, 9_970_000_000
    monkeypatch.setattr(observe_objects, "time", SimpleNamespace(monotonic_ns=lambda: now))
    scans = iter([boundary-10_000_000, boundary+10_000_000])
    seen = []

    class Objects:
        async def snapshot(self):
            stamp = next(scans)
            seen.append(stamp)
            return dict(vision_generation=1, odometry_epoch={"generation": 1},
                processed_image={"measurement_ns": now-10_000_000},
                objects=[dict(object_id="chair", image_measurement_ns=now-10_000_000,
                    range_scan_ns=stamp, range_status="FRESH", range_valid_until_ns=now+100_000_000)])

    @asynccontextmanager
    async def objects():
        yield Objects()

    result = asyncio.run(observe_objects.run(SimpleNamespace(objects=objects), after_ns=boundary, target_id="chair"))
    assert len(seen) == 2 and result["objects"][0]["range_scan_ns"] > boundary


@pytest.mark.parametrize("fresh_at_admission, changed_activity", [(True, False), (False, False), (True, True)])
def test_inspection_result_survives_speech_wait_only_for_its_admitted_activity(fresh_at_admission, changed_activity):
    now = [10_000_000_000]
    clock = lambda: now[0]
    world = PublicWorldModel(clock_ns=clock)
    robot = SimpleNamespace(execute=lambda *args, **kwargs: None)
    behaviors = SimpleNamespace(revoke=lambda reason: None)
    brain = BrainCore(robot, behaviors, world, clock_ns=clock)
    try:
        started = LifeExecution(brain).start_life("run", "source", exercise_motion=False, observe_environment=True)
        activity = dict(activity_id="inspection", skill="observe_objects", type="object_inspection",
                        selected_ns=now[0]-3_000_000_000, wait_s=0)
        life = dict(started["life"], phase="ACTIVE", activity=activity)
        brain._change(started["goal_id"], "LIFE_ACTIVITY_SELECTED", life=tuple(sorted(life.items())))
        image_ns = now[0]-(20_000_000 if fresh_at_admission else 2_000_000_000)
        LifeExecution(brain).life_environment("run", dict(running=True, vision_generation=1, odometry_epoch={"generation": 1},
            observed_monotonic_ns=now[0], objects=[], processed_image={"measurement_ns": image_ns}))
        identity = "inspection"
        if changed_activity:
            identity = "next-inspection"
            life = dict(brain.snapshot()["primary_goal"]["life"])
            life["activity"] = dict(activity, activity_id=identity)
            brain._change(started["goal_id"], "LIFE_ACTIVITY_SELECTED", life=tuple(sorted(life.items())))
        now[0] += 3_000_000_000  # Incidental speech completes after the camera result.
        if fresh_at_admission and not changed_activity:
            completed = LifeExecution(brain).complete_life_activity("run", identity)
            evidence = completed["life"]["activity"]["outcome"]
            assert evidence["image_measurement_ns"] == image_ns
            assert evidence["activity_id"] == "inspection"
        else:
            with pytest.raises(RuntimeError, match="LIFE_OBJECT_INSPECTION_UNPROVEN"):
                LifeExecution(brain).complete_life_activity("run", identity)
    finally:
        brain.revoke("TEST_FINISHED")
