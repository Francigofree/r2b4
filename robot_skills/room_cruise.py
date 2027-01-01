"""Finite, LLM-free RoomCruise through the canonical behavior owner.

The host releases a runtime started by this invocation after its terminal event.
A pre-existing operator runtime and its capture settings remain session-owned.
"""
import asyncio
import math
import time


def _validate_duration(duration_s):
    if (type(duration_s) not in (int, float) or not math.isfinite(duration_s)
            or not 0 < duration_s <= 3600):
        raise ValueError("duration_s must be finite and in (0, 3600]")


async def run(robot, duration_s=300, max_v_mps=None, max_omega_rad_s=None,
              capture_mode=None, capture_hz=None, capture=True, **preferences):
    return await _run_timed_behavior(robot, "room_cruise", duration_s, max_v_mps,
                                     max_omega_rad_s, capture_mode, capture_hz, capture=capture,
                                     preferences=preferences)


async def _run_timed_behavior(robot, name, duration_s, max_v_mps,
                              max_omega_rad_s, capture_mode, capture_hz, *, capture=True,
                              preferences=None):
    # Shared by the two saved timed motion skills; navigation and person
    # selection stay entirely in their existing canonical behavior owners.
    prefix = name.upper()
    _validate_duration(duration_s)
    if type(capture) is not bool:
        raise ValueError("capture must be bool")
    parameters = {key: value for key, value in {
        "max_v_mps": max_v_mps, "max_omega_rad_s": max_omega_rad_s,
        "capture_mode": capture_mode, "capture_hz": capture_hz,
    }.items() if value is not None}
    parameters["capture"] = capture
    # Provider-owned cruise preferences remain semantic parameters. Validate
    # names at the canonical boundary; lifecycle/identity fields cannot be
    # overridden by a saved skill caller.
    if preferences:
        if set(preferences) & {"session_owner_pid", "session_watchdog_s", "max_duration_s",
                               "completion_on_duration", "name", "duration_s"}:
            raise ValueError("skill lifecycle parameters cannot be overridden")
        parameters.update(preferences)
    session = await asyncio.wait_for(robot.read("motion.session"), 2)
    if session.get("running") is True:
        parameters.update(capture_mode=session["recording"]["mode"], capture_hz=session["recording"]["hz"])
    elif session.get("running") is not False:
        raise RuntimeError("MOTION_SESSION_UNAVAILABLE")
    needs_navigation = name in {"room_cruise", "follow_person", "face_person"}
    if session.get("running") is False or needs_navigation:
        # Cold device readiness is preparation, not part of the requested
        # execution interval or the behavior's bounded admission deadline.
        await robot.call("motion.prepare", **{
            key: value for key, value in parameters.items() if key in {"capture_mode", "capture_hz"}
        }, **({"following": True} if name in {"follow_person", "face_person"}
              else {"navigation": True} if needs_navigation else {}))
    parameters.update(max_duration_s=duration_s, completion_on_duration=True,
                      session_watchdog_s=duration_s + 30)
    state = (await robot.call("behavior.start", name=name, **parameters) if name == "face_person"
             else await robot.call("behavior." + name, **parameters))
    identity = state.get("behavior_id")
    if not isinstance(identity, str) or not identity:
        raise RuntimeError(prefix + "_IDENTITY_MISSING")
    deadline = time.monotonic() + duration_s + 30
    try:
        while True:
            if state.get("behavior_id") != identity:
                raise RuntimeError(prefix + "_REPLACED")
            lifecycle = state.get("lifecycle")
            if lifecycle == "COMPLETED":
                return {"status": "COMPLETED", "reason": state.get("reason"),
                        "behavior_id": identity, "mission_id": state.get("mission_id"),
                        "requested_duration_s": duration_s,
                        "execution_started_ns": state.get("execution_started_ns"),
                        "measurement_time_ns": state.get("measurement_time_ns")}
            if lifecycle not in {"STARTING", "ACTIVE"}:
                raise RuntimeError(prefix + "_" + str(lifecycle) + ":" + str(state.get("reason")))
            if time.monotonic() >= deadline:
                raise TimeoutError(prefix + "_COMPLETION_TIMEOUT")
            await asyncio.sleep(0.5)
            try:
                state = await asyncio.wait_for(robot.read("behavior.state"), 2)
            except TimeoutError:
                # This is an idempotent observation, not a new command. Keep
                # the original behavior identity and absolute deadline; a
                # delayed reply cannot prove completion or extend motion.
                continue
    finally:
        # Never use global STOP here: it would revoke the skill itself. The host
        # independently stops its canonical intent on worker error/cancellation.
        if state.get("behavior_id") == identity and state.get("lifecycle") in {"STARTING", "ACTIVE"}:
            await robot.call("behavior.cancel", reason=prefix + "_SKILL_EXIT")
