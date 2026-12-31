"""Wait for the shared camera/LiDAR source, return tracks, then release own demand."""
import asyncio
import time
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, timeout_s: float = 20, after_ns: int = 0, target_id: str | None = None, settle_s: float = 0) -> dict:
    seconds(timeout_s, maximum=60)
    seconds(settle_s, "settle_s", maximum=timeout_s, zero=True)
    if type(after_ns) is not int or after_ns < 0:
        raise ValueError("after_ns must be a nonnegative monotonic timestamp")
    if target_id is not None and (not isinstance(target_id, str) or not 0 < len(target_id) <= 256):
        raise ValueError("target_id must be a bounded track identity")
    async with robot.objects() as objects:
        started = asyncio.get_running_loop().time()
        deadline = started + timeout_s
        while True:
            state = await objects.snapshot()
            if state.get("error"):
                raise RuntimeError("OBJECT_OBSERVATION_FAILED:" + str(state["error"]))
            image_ns = (state.get("processed_image") or {}).get("measurement_ns", -1)
            now = time.monotonic_ns()
            new_observation = (type(image_ns) is int and image_ns >= after_ns
                and 0 <= now-image_ns < 500_000_000
                or any(type(obj.get("image_measurement_ns")) is int
                       and after_ns <= obj["image_measurement_ns"] <= now
                       and 0 <= now-obj["image_measurement_ns"] < 500_000_000
                       and type(obj.get("range_scan_ns")) is int and obj["range_scan_ns"] >= after_ns
                       and 0 <= now-obj["range_scan_ns"] < 500_000_000
                       and obj.get("range_status") == "FRESH"
                       and type(obj.get("range_valid_until_ns")) is int and now < obj["range_valid_until_ns"]
                       for obj in state.get("objects", ())))
            target = next((obj for obj in state.get("objects", ()) if obj.get("object_id") == target_id), None)
            if target is not None and (type(target.get("range_scan_ns")) is not int
                    or target["range_scan_ns"] < after_ns):
                new_observation = False  # A newer image cannot renew pre-arrival range evidence.
            if (state.get("vision_generation") and state.get("odometry_epoch") and new_observation
                    and asyncio.get_running_loop().time() >= started + settle_s):
                return state
            if asyncio.get_running_loop().time() >= deadline:
                raise TimeoutError("OBJECT_SOURCE_STARTUP_TIMEOUT")
            await asyncio.sleep(.2)
