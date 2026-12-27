"""Wait for the shared camera/LiDAR source, return tracks, then release own demand."""
import asyncio
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, timeout_s: float = 20, after_ns: int = 0) -> dict:
    seconds(timeout_s, maximum=60)
    if type(after_ns) is not int or after_ns < 0:
        raise ValueError("after_ns must be a nonnegative monotonic timestamp")
    async with robot.objects() as objects:
        deadline = asyncio.get_running_loop().time() + timeout_s
        while True:
            state = await objects.snapshot()
            if state.get("error"):
                raise RuntimeError("OBJECT_OBSERVATION_FAILED:" + str(state["error"]))
            image_ns = (state.get("processed_image") or {}).get("measurement_ns", -1)
            new_observation = (after_ns == 0 or type(image_ns) is int and image_ns >= after_ns
                or any(type(obj.get("image_measurement_ns")) is int
                       and obj["image_measurement_ns"] >= after_ns
                       and type(obj.get("range_scan_ns")) is int and obj["range_scan_ns"] >= after_ns
                       for obj in state.get("objects", ())))
            if state.get("vision_generation") and state.get("odometry_epoch") and new_observation:
                return state
            if asyncio.get_running_loop().time() >= deadline:
                raise TimeoutError("OBJECT_SOURCE_STARTUP_TIMEOUT")
            await asyncio.sleep(.2)
