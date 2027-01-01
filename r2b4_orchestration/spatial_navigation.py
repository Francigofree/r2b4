"""Shared skill lifecycle for remembered place and object navigation."""
import asyncio
import math
import time


async def navigate(robot, entity_id, *, behavior="navigate_place", timeout_s=90,
                   localization_timeout_s=90, observations=None, **parameters):
    if not isinstance(entity_id, str) or not entity_id.strip() or len(entity_id) > 256:
        raise ValueError("entity_id must be a bounded nonempty string")
    for value, limit in ((timeout_s, 3600), (localization_timeout_s, 120)):
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= limit:
            raise ValueError("timeouts must be finite positive bounded seconds")
    if not (await robot.spatial_query(entity_id=entity_id)).get("entities"):
        raise ValueError("SPATIAL_TARGET_UNKNOWN:" + entity_id)
    await robot.call("motion.prepare")
    await robot.call("motion.prepare", navigation=True)
    deadline = time.monotonic() + localization_timeout_s
    while True:
        if observations is not None:
            await observations.snapshot()
        if (await robot.spatial_query(entity_id=entity_id, require_current=True)).get("entities"):
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("PLACE_LOCALIZATION_TIMEOUT:" + entity_id)
        await asyncio.sleep(.2)
    if observations is not None:
        await observations.snapshot()
    state = await robot.call("behavior.start", name=behavior, entity_id=entity_id,
        max_duration_s=timeout_s, session_watchdog_s=timeout_s + 5,
        **{key: value for key, value in parameters.items() if value is not None})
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
            await asyncio.sleep(.1 if observations is not None else .2)
            if observations is not None:
                await observations.snapshot()
            state = await robot.read("behavior.state")
    finally:
        if state.get("behavior_id") == identity and state.get("lifecycle") in {"STARTING", "ACTIVE"}:
            await robot.call("behavior.cancel", reason="PLACE_NAVIGATION_SKILL_EXIT")


def navigation_recovery_recipe(navigation):
    target = navigation["target_entity_id"]
    return {"entry": "navigate", "nodes": [
        {**navigation, "node_id": "navigate", "kind": "action", "on_failure": "refresh", "failure_on": ["NO_PATH"]},
        {"node_id": "refresh", "kind": "world_wait", "timeout_s": 5,
         "condition": {"entity_id": target, "attribute": "location", "predicate": "exists", "require_current": True,
                       "newer_than_node_entry": True},
         "on_success": "retry", "on_failure": "report", "failure_on": ["TIMEOUT"]},
        {**navigation, "node_id": "retry", "kind": "action", "on_failure": "report", "failure_on": ["NO_PATH"]},
        {"node_id": "report", "kind": "report", "message": "A célhoz nem lett igazolt járható út vagy új, használható céladat.", "failure_code": "NO_PATH"},
    ]}
