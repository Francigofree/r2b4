"""Reach a taught place through the invocation-owned navigation behavior."""
import asyncio
import math
import time


async def run(robot, entity_id, timeout_s=90, localization_timeout_s=20,
              max_v_mps=None, max_omega_rad_s=None):
    if not isinstance(entity_id, str) or not entity_id.strip() or len(entity_id) > 256:
        raise ValueError("entity_id must be a bounded nonempty string")
    for value, limit in ((timeout_s, 3600), (localization_timeout_s, 120)):
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= limit:
            raise ValueError("timeouts must be finite positive bounded seconds")
    known = await robot.spatial_query(entity_id=entity_id)
    if not known.get("entities"):
        raise ValueError("PLACE_UNKNOWN:" + entity_id)
    await robot.call("motion.prepare", navigation=True)
    deadline = time.monotonic() + localization_timeout_s
    while not (await robot.spatial_query(entity_id=entity_id, require_current=True)).get("entities"):
        if time.monotonic() >= deadline:
            raise TimeoutError("PLACE_LOCALIZATION_TIMEOUT:" + entity_id)
        await asyncio.sleep(.2)
    parameters = {key: value for key, value in {
        "max_v_mps": max_v_mps, "max_omega_rad_s": max_omega_rad_s}.items() if value is not None}
    state = await robot.call("behavior.start", name="navigate_place", entity_id=entity_id,
        max_duration_s=timeout_s, session_watchdog_s=timeout_s + 5, **parameters)
    identity = state.get("behavior_id")
    if not isinstance(identity, str) or not identity:
        raise RuntimeError("PLACE_NAVIGATION_IDENTITY_MISSING")
    deadline = time.monotonic() + timeout_s + 5
    try:
        while True:
            if state.get("behavior_id") != identity:
                raise RuntimeError("PLACE_NAVIGATION_REPLACED")
            lifecycle = state.get("lifecycle")
            if lifecycle == "COMPLETED":
                return {"status": "COMPLETED", "entity_id": entity_id, "behavior_id": identity,
                        "mission_id": state.get("mission_id"), "reason": state.get("reason"),
                        "place": state.get("result"), "measurement_time_ns": state.get("measurement_time_ns")}
            if lifecycle not in {"STARTING", "ACTIVE"}:
                raise RuntimeError("PLACE_NAVIGATION_" + str(lifecycle) + ":" + str(state.get("reason")))
            if time.monotonic() >= deadline:
                raise TimeoutError("PLACE_NAVIGATION_TIMEOUT")
            await asyncio.sleep(.2)
            state = await robot.read("behavior.state")
    finally:
        if state.get("behavior_id") == identity and state.get("lifecycle") in {"STARTING", "ACTIVE"}:
            await robot.call("behavior.cancel", reason="PLACE_NAVIGATION_SKILL_EXIT")
