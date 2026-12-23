"""Wait for the shared camera/LiDAR source, return tracks, then release own demand."""
import asyncio
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, timeout_s: float = 20) -> dict:
    seconds(timeout_s, maximum=60)
    async with robot.objects() as objects:
        deadline = asyncio.get_running_loop().time() + timeout_s
        while True:
            state = await objects.snapshot()
            if state.get("error"):
                raise RuntimeError("OBJECT_OBSERVATION_FAILED:" + str(state["error"]))
            if state.get("vision_generation") and state.get("odometry_epoch"):
                return state
            if asyncio.get_running_loop().time() >= deadline:
                raise TimeoutError("OBJECT_SOURCE_STARTUP_TIMEOUT")
            await asyncio.sleep(.2)
