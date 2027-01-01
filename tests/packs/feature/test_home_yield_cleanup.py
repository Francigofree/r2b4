"""A child's terminal report cannot replace the canonical replan STOP proof."""
import asyncio
import threading
import time

import pytest

from tests.packs.feature.test_home_life import HomeBackend, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import eventually, robot_service
from tests.packs.feature.test_skill_audio import audio_stack


@pytest.mark.parametrize("problem", ["stale_stop", "child_cleanup_error"])
def test_home_yield_rejects_unproven_stop_or_unexpected_child_cleanup(tmp_path, problem):
    class Backend(HomeBackend):
        stale_stop = False
        def read(self, resource):
            state = super().read(resource)
            if resource == "v3.status" and self.stale_stop:
                state["monotonic_ns"] = time.monotonic_ns()-2_000_000_000
            return state

    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=Backend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                if problem == "child_cleanup_error":
                    owner.skill_library.update("room_cruise", '''
import asyncio
async def run(robot, **parameters):
    await robot.call("behavior.room_cruise", max_duration_s=10, completion_on_duration=True)
    while True:
        state = await robot.read("behavior.state")
        if state["lifecycle"] == "CANCELLED":
            raise OSError("child resource cleanup failed")
        await asyncio.sleep(.02)
''')
                observed = threading.Event()
                dispatch = owner.dispatch
                def delayed_yield(request):
                    result = dispatch(request)
                    if (request.get("resource") == "behavior.state"
                            and result.get("lifecycle") == "CANCELLED"
                            and result.get("reason") == "LIFE_REPLAN"):
                        observed.set()
                    if request.get("action") == "brain.life.review" and result.get("status") == "YIELD":
                        backend.stale_stop = problem == "stale_stop"
                        assert observed.wait(2)
                    return result
                owner.dispatch = delayed_yield
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=4, activity_s=10, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=7)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "FAILED", result
                    assert ("LIFE_STATUS_STALE" if problem == "stale_stop"
                            else "LIFE_CHILD_CLEANUP_FAILED") in result["error"]
                    assert not backend.active
                    assert not any(action == "v3.command.navigate" for action, _ in backend.calls)
                    assert not owner.world.read("skill:run:"+run["run_id"], "visits").observation
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
