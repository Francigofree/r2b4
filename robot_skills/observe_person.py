"""Return current anonymous person tracks using a temporary, owned detector demand.

No detection is a valid observation, not a sensor error or named recognition.
"""
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, ready_timeout_s: float = 15) -> dict:
    seconds(ready_timeout_s, "ready_timeout_s", 30)
    # The existing object consumer prepares Following and native odometry
    # without starting Motion Core. Track reads themselves never launch it.
    async with robot.objects() as objects:
        await objects.snapshot()
        async with robot.observe(object_kind="person", ready_timeout_s=ready_timeout_s) as observer:
            return await observer.person_state()
