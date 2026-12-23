"""Small lifecycle helpers for ordinary LVL0 skill sources; no robot state."""
import asyncio
import math


def seconds(value, name="timeout_s", maximum=3600, *, zero=False):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or not (0 <= value <= maximum if zero else 0 < value <= maximum)):
        raise ValueError(f"{name} must be finite and in {'[0' if zero else '(0'}, {maximum}]")
    return value


async def behavior(robot, name, timeout_s, **parameters):
    """Await the same behavior identity; success is completion, never admission."""
    seconds(timeout_s)
    state = await robot.call("behavior.start", name=name, max_duration_s=timeout_s,
                             session_watchdog_s=timeout_s + 5, **parameters)
    identity = state.get("behavior_id")
    if not identity:
        raise RuntimeError("BEHAVIOR_IDENTITY_MISSING")
    deadline = asyncio.get_running_loop().time() + timeout_s + 5
    try:
        while True:
            if state.get("behavior_id") != identity:
                raise RuntimeError("BEHAVIOR_REPLACED")
            if state.get("lifecycle") == "COMPLETED":
                return {"status": "COMPLETED", **state}
            if state.get("lifecycle") not in {"STARTING", "ACTIVE"}:
                raise RuntimeError("BEHAVIOR_FAILED:" + str(state.get("reason")))
            if asyncio.get_running_loop().time() >= deadline:
                raise TimeoutError("BEHAVIOR_COMPLETION_TIMEOUT")
            await asyncio.sleep(.2)
            state = await robot.read("behavior.state")
    finally:
        if state.get("behavior_id") == identity and state.get("lifecycle") in {"STARTING", "ACTIVE"}:
            await robot.call("behavior.cancel", reason="BASIC_SKILL_EXIT")


async def finite_motion(robot, action, timeout_s, **parameters):
    seconds(timeout_s)
    try:
        await robot.call("motion.prepare", navigation=True)
        result = await robot.call(action, finite_timeout_s=timeout_s,
            session_watchdog_s=timeout_s + 5, capture=False, **parameters)
    except (asyncio.CancelledError, TimeoutError, OSError):
        # Closing a waiting socket alone cannot revoke an admitted primitive.
        # Finite-command cancellation therefore ends the whole invocation;
        # the priority STOP route also fences already-pending submissions.
        await asyncio.shield(robot.stop())
        raise
    if result.get("status") != "COMPLETED":
        raise RuntimeError("MOTION_NOT_COMPLETED:" + str(result))
    return result
