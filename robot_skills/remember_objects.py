"""Observe and retain stationary objects using shared camera/LiDAR perception."""
import asyncio
import math
import time


async def run(robot, duration_s=8, startup_timeout_s=20, localization_timeout_s=90):
    if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or not 2 <= duration_s <= 60:
        raise ValueError("duration_s must be in 2..60 seconds")
    if (type(startup_timeout_s) not in (int, float) or not math.isfinite(startup_timeout_s)
            or not 0 < startup_timeout_s <= 60):
        raise ValueError("startup_timeout_s must be in (0, 60]")
    await robot.call("motion.prepare")
    if (type(localization_timeout_s) not in (int, float) or not math.isfinite(localization_timeout_s)
            or not 0 < localization_timeout_s <= 120):
        raise ValueError("localization_timeout_s must be in (0, 120]")
    deadline = time.monotonic()+localization_timeout_s
    while True:
        context = await robot.read("spatial.context")
        if (context.get("persistent_map") or {}).get("localized") is True:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("OBJECT_MAP_LOCALIZATION_TIMEOUT")
        await asyncio.sleep(.2)
    seen = set()
    async with robot.objects() as objects:
        deadline = time.monotonic()+startup_timeout_s
        while True:
            state = await objects.snapshot()
            if state.get("error"):
                raise RuntimeError("OBJECT_OBSERVATION_FAILED:"+str(state["error"]))
            if state.get("vision_generation") and state.get("odometry_epoch"):
                break
            if time.monotonic() >= deadline:
                raise TimeoutError("OBJECT_SOURCE_STARTUP_TIMEOUT")
            await asyncio.sleep(.2)
        started_ns = time.monotonic_ns()
        deadline = time.monotonic()+duration_s
        while time.monotonic() < deadline:
            state = await objects.snapshot()
            if state.get("error"):
                raise RuntimeError("OBJECT_OBSERVATION_FAILED:"+str(state["error"]))
            seen.update(obj["object_id"] for obj in state.get("objects", ())
                        if obj.get("range_status") == "FRESH")
            await asyncio.sleep(.2)
    spatial = await robot.spatial_query(limit=64)
    remembered = [fact for entity in spatial.get("entities", ()) for fact in entity["facts"]
                  if fact["domain"] == "object_landmark" and fact["value"]["track_id"] in seen
                  and fact["value"].get("state") == "STATIONARY"
                  and fact["measurement_time_ns"] >= started_ns]
    if not remembered:
        raise RuntimeError("NO_STATIONARY_OBJECT_OBSERVED")
    saved = await robot.call("world.save")
    if saved.get("durability") != "SAVED":
        raise RuntimeError("OBJECT_MEMORY_NOT_DURABLE")
    return {"status": "REMEMBERED", "objects": remembered, "motion_authority": False, **saved}
