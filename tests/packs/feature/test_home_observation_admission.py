"""Inspection uses fresh source data and keeps its admitted historical result."""
import asyncio
from contextlib import asynccontextmanager
from types import SimpleNamespace

import pytest

from robot_skills import observe_objects
from r2b4_orchestration.brain_core import BrainCore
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


@pytest.mark.parametrize("fresh_at_admission", [True, False])
def test_inspection_result_survives_speech_wait_only_if_admitted_fresh(fresh_at_admission):
    now = [10_000_000_000]
    clock = lambda: now[0]
    world = PublicWorldModel(clock_ns=clock)
    brain = BrainCore(None, None, world, clock_ns=clock)
    try:
        started = brain.start_life("run", "source", exercise_motion=False, observe_environment=True)
        activity = dict(activity_id="inspection", skill="observe_objects", type="object_inspection",
                        selected_ns=now[0]-3_000_000_000, wait_s=0)
        life = dict(started["life"], phase="ACTIVE", activity=activity)
        brain._change(started["goal_id"], "LIFE_ACTIVITY_SELECTED", life=tuple(sorted(life.items())))
        image_ns = now[0]-(20_000_000 if fresh_at_admission else 2_000_000_000)
        brain.life_environment("run", dict(running=True, vision_generation=1, odometry_epoch={"generation": 1},
            observed_monotonic_ns=now[0], objects=[], processed_image={"measurement_ns": image_ns}))
        now[0] += 3_000_000_000  # Incidental speech completes after the camera result.
        if fresh_at_admission:
            completed = brain.complete_life_activity("run", "inspection")
            evidence = completed["life"]["activity"]["outcome"]
            assert evidence["image_measurement_ns"] == image_ns
            assert evidence["activity_id"] == "inspection"
        else:
            with pytest.raises(RuntimeError, match="LIFE_OBJECT_INSPECTION_UNPROVEN"):
                brain.complete_life_activity("run", "inspection")
    finally:
        brain.preempt("TEST_FINISHED")
