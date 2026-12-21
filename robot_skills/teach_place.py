"""Remember the current position in a localized saved SLAM graph."""
import asyncio
import math
import time


async def run(robot, entity_id, name, request_id, localization_timeout_s=20):
    if any(not isinstance(value, str) or not value.strip() or len(value) > limit
           for value, limit in ((entity_id, 256), (name, 96), (request_id, 256))):
        raise ValueError("entity_id, name and request_id must be bounded nonempty strings")
    if (type(localization_timeout_s) not in (int, float) or not math.isfinite(localization_timeout_s)
            or not 0 < localization_timeout_s <= 120):
        raise ValueError("localization_timeout_s must be in (0, 120]")
    await robot.call("motion.prepare")
    deadline = time.monotonic() + localization_timeout_s
    while True:
        try:
            result = await robot.call("spatial.teach_place", entity_id=entity_id, name=name, request_id=request_id)
        except RuntimeError as exc:
            if "PLACE_TEACHING_REQUIRES_LOCALIZED_SAVED_MAP" not in str(exc):
                raise
        else:
            if result.get("durability") != "SAVED":
                raise RuntimeError("PLACE_TEACHING_NOT_DURABLE")
            return result
        if time.monotonic() >= deadline:
            raise TimeoutError("PLACE_LOCALIZATION_TIMEOUT")
        await asyncio.sleep(.2)
