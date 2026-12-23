"""Return independent native sensor/odometry observations with validity and lineage.

Unavailable or stale devices stay explicit in the result; no motion is started.
"""
import asyncio
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, timeout_s: float = 5) -> dict:
    seconds(timeout_s, maximum=30)
    async with robot.measurements() as measurements:
        deadline = asyncio.get_running_loop().time() + timeout_s
        while True:
            state = await measurements.snapshot()
            if state.get("state") != "NO_DATA" or asyncio.get_running_loop().time() >= deadline:
                return state
            await asyncio.sleep(.1)
