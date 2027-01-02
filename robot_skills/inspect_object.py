"""Bounded reobservation of one landmark, with at most two small viewpoints.

A candidate ends this procedure; the enclosing task independently qualifies
the actual source evidence before naming or retaining a successful visit.
"""
import asyncio
import time

from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, entity_id: str, timeout_s: float = 30, after_ns: int = 0,
              settle_s: float = 1.2):
    seconds(timeout_s, maximum=60)
    seconds(settle_s, "settle_s", maximum=5, zero=True)
    if not isinstance(entity_id, str) or not entity_id.startswith("object_landmark:") or len(entity_id) > 256:
        raise ValueError("inspect_object requires a bounded landmark entity_id")
    if type(after_ns) is not int or after_ns < 0:
        raise ValueError("after_ns must be nonnegative")
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_s
    views = []

    async def observe(boundary, settle):
        state = await robot.skill.invoke("observe_objects", timeout_s=max(.001, deadline-loop.time()),
                                          after_ns=boundary, settle_s=settle)
        known = await robot.skill.invoke("query_spatial", entity_id=entity_id, require_current=True)
        # This is the landmark owner's association, never a new proximity or
        # label matcher. Original source times must belong to this viewpoint.
        for entity in known.get("entities", ()):
            for fact in entity["facts"]:
                value = fact.get("value") or {}
                if (fact.get("domain") != "object_landmark" or fact.get("freshness") != "FRESH"
                        or fact.get("conflicts") or value.get("state") != "STATIONARY"
                        or value.get("track_epoch") != known.get("clock_epoch")):
                    continue
                for obj in state.get("objects", ()):
                    now = time.monotonic_ns()
                    if (obj.get("object_id") == value.get("track_id") and obj.get("label") == value.get("label")
                            and all(state.get(key) == value.get(key) for key in
                                    ("tracker_generation", "vision_generation", "odometry_epoch"))
                            and all(type(obj.get(key)) is int and boundary <= obj[key] <= now
                                    and now-obj[key] < 500_000_000
                                    for key in ("image_measurement_ns", "range_scan_ns"))
                            and type(obj.get("range_valid_until_ns")) is int and now < obj["range_valid_until_ns"]
                            and obj.get("range_status") == "FRESH"):
                        return True
        return False

    try:
        async with asyncio.timeout(timeout_s):
            boundary = max(after_ns, time.monotonic_ns())
            views.append({"after_ns": boundary, "turn_deg": 0})
            found = await observe(boundary, settle_s)
            hold_until = min(deadline, loop.time()+3)
            while not found and loop.time() < hold_until:
                found = await observe(boundary, min(.2, max(0, deadline-loop.time())))
            for angle in (15, -30):
                if found:
                    break
                await asyncio.sleep(0)  # Deliver cancellation before another motion request.
                remaining = deadline-loop.time()
                if remaining <= settle_s:
                    break
                await robot.skill.invoke("turn_by", angle_deg=angle,
                    timeout_s=min(8, remaining-settle_s), max_omega_rad_s=.25)
                boundary = time.monotonic_ns()
                views.append({"after_ns": boundary, "turn_deg": angle})
                found = await observe(boundary, settle_s)
            return {"status": "CANDIDATE" if found else "UNCONFIRMED",
                    "reason": None if found else "OBJECT_NOT_REOBSERVED", "views": views}
    except TimeoutError:
        return {"status": "UNCONFIRMED", "reason": "INSPECTION_DEADLINE", "views": views}
    except RuntimeError as exc:
        if not str(exc).startswith(("OBJECT_OBSERVATION_FAILED:", "MOTION_NOT_COMPLETED:")):
            raise
        return {"status": "UNCONFIRMED", "reason": str(exc).split(":", 1)[0], "views": views}
