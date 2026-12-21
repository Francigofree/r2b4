"""Patrol, interrupt for one fresh person, approach and greet, then resume RC.

duration_s counts RC execution time, excluding preparation and the encounter.
Checks are relative to each RC phase's acknowledged execution start. Resume
starts a new RC mission, not a saved trajectory. At most one encounter is tried.
"""
import asyncio
import json
import math
import time

from r2b4_orchestration.person_identity import (
    _context, _fresh_tracks, _source_values, qualified_track_reference,
)
from robot_skills.room_cruise import _validate_duration


def _number(value, name, minimum, maximum):
    if type(value) not in (int, float) or not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(name + " is outside its finite range")


def _observation(state, target=None):
    """Use actual observed tracks and pose from the same independent owner."""
    now = time.monotonic_ns()
    try:
        context, stamp, _, tracks = _context(state, now)
    except ValueError:
        return "GAP", None
    image = state.get("processed_image") or {}
    measured = image.get("measurement_ns")
    if type(measured) is not int or not 0 <= now - measured < 500_000_000:
        return "GAP", None
    if target is None:
        visible = _fresh_tracks(tracks, stamp, now, 350_000_000, context[0])
        if not visible:
            # A fresh empty image differs from a detected person without range.
            return ("ABSENT" if image.get("person_count") == 0 else "GAP"), None
        track = min(visible.values(), key=lambda row: (-row["confidence"], row["track_id"]))
        reference = {key: value for key, value in _source_values(context).items() if key != "frame_id"}
        reference["target_track_id"] = track["track_id"]
    else:
        reference = target
        track = qualified_track_reference(reference, state, now=now)
        if track is None:
            return "LOST", None
    pose = state.get("robot_pose") or {}
    pose_stamp = pose.get("measurement_ns")
    if (type(pose_stamp) is not int or not 0 <= now - pose_stamp < 350_000_000
            or any(type(pose.get(key)) not in (int, float) or not math.isfinite(pose[key])
                   for key in ("x_m", "y_m", "yaw_rad"))):
        return "GAP", None
    dx, dy = track["x_m"] - pose["x_m"], track["y_m"] - pose["y_m"]
    bearing = math.atan2(dy, dx) - pose["yaw_rad"]
    return "PERSON", {"target": reference, "distance_m": math.hypot(dx, dy),
        "bearing_rad": math.atan2(math.sin(bearing), math.cos(bearing)),
        "measurement_ns": track["measurement_monotonic_ns"]}


async def _stopped(robot):
    after = time.monotonic_ns()
    deadline = time.monotonic() + 3
    while True:
        state = await asyncio.wait_for(robot.read("v3.status"), 2)
        if state.get("fault_layer") or state.get("safety_decision") == "FAULT":
            raise RuntimeError("PATROL_RUNTIME_FAULT")
        if (state.get("monotonic_ns", 0) > after and (state.get("mission") or {}).get("mode") == "STOP"
                and state.get("safety_decision") == "STOP"
                and state.get("enabled") is False
                and state.get("left_output") == state.get("right_output") == 0):
            return state["monotonic_ns"]
        if time.monotonic() >= deadline:
            raise TimeoutError("PATROL_PHASE_STOP_NOT_OBSERVED")
        await asyncio.sleep(.05)


async def _cancel(task):
    if task.cancelled():
        return
    if not task.done():
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            # Child cancellation is a phase change; parent cancellation is
            # the task's STOP and must propagate even when it races cleanup.
            if asyncio.current_task().cancelling():
                raise
    else:
        # A concurrent terminal failure must never become a normal transition.
        task.result()


async def _phase_end(robot, name):
    state = await robot.read("behavior.state")
    if (state.get("name") == name and (state.get("lifecycle") == "COMPLETED"
            or state.get("lifecycle") == "CANCELLED"
            and state.get("reason") == name.upper() + "_SKILL_EXIT")):
        return state
    # The child's last poll can precede a host failure. Cancelling its Python
    # wait must not hide that failure or an external behavior cancellation.
    raise RuntimeError("PATROL_PHASE_FAILED:" + str(state.get("reason")))


def _camera_presence(camera):
    maximum_age = camera.get("measurement_max_age_ns")
    if type(camera.get("person_present")) is not bool or type(maximum_age) is not int or maximum_age <= 0:
        raise RuntimeError("PATROL_OBSERVER_API_MISMATCH: restart the idle vision owner")
    measured = camera.get("last_measurement_monotonic_ns")
    fresh = (camera.get("measurement_state") == "FRESH" and type(measured) is int
             and 0 <= time.monotonic_ns() - measured <= maximum_age)
    return ("PERSON" if camera["person_present"] else "ABSENT") if fresh else "GAP"


async def _check_camera(observer, wait_s=.75):
    # A periodic check can land between detector results. Wait for a fresh
    # result within a small window instead of aliasing the camera cadence.
    deadline = time.monotonic() + wait_s
    while True:
        kind = _camera_presence(await observer.status())
        if kind != "GAP" or time.monotonic() >= deadline:
            return kind
        await asyncio.sleep(.05)


async def _patrol(robot, observer, remaining, interval, check, parameters, checks):
    issued_ns = time.monotonic_ns()
    task = asyncio.create_task(robot.skill.invoke("room_cruise", duration_s=remaining, **parameters))
    started = None
    next_check = None
    try:
        while not task.done():
            await asyncio.wait({task}, timeout=.1)
            if task.done():
                break
            state = await robot.read("behavior.state")
            if state.get("name") != "room_cruise" or state.get("lifecycle") not in {"STARTING", "ACTIVE"}:
                continue
            started = state.get("execution_started_ns")
            if type(started) is not int or started < issued_ns or not check:
                continue
            if next_check is None:
                next_check = started + int(interval * 1e9)
            if time.monotonic_ns() < next_check:
                continue
            kind = await _check_camera(observer)
            checks[kind] = checks.get(kind, 0) + 1
            next_check = time.monotonic_ns() + int(interval * 1e9)
            if kind == "PERSON" and not task.done():
                elapsed = min(remaining, max(0., (time.monotonic_ns() - started) / 1e9))
                await _cancel(task)
                terminal = await _phase_end(robot, "room_cruise")
                await _stopped(robot)
                if terminal["lifecycle"] == "COMPLETED":
                    return remaining, None, terminal
                return elapsed, True, state
        result = await task
        return remaining, None, result
    finally:
        await _cancel(task)


def _near(person, distance, bearing):
    return (person is not None and .8 <= person["distance_m"] <= distance
            and abs(person["bearing_rad"]) <= bearing)


def _target_measurement(state, target):
    # Liveness of an already bound target is separate from arrival evidence.
    # Prediction can retain identity, but polling cannot renew its source time.
    now = time.monotonic_ns()
    try:
        context, _, _, tracks = _context(state, now)
    except ValueError:
        return None
    if any(target.get(k) != v for k, v in _source_values(context).items() if k != "frame_id"):
        return None
    for track in tracks:
        stamp = track.get("measurement_monotonic_ns")
        if (track.get("track_id") == target["target_track_id"] and type(stamp) is int
                and 0 <= now - stamp < 2_000_000_000):
            return stamp / 1e9
    return None


async def _approach(robot, observer, person, timeout, lost_timeout, distance, bearing, parameters):
    target = person["target"]
    issued_ns = time.monotonic_ns()
    task = asyncio.create_task(robot.skill.invoke("follow_person", duration_s=timeout,
        target_track_id=target["target_track_id"], **parameters))
    deadline = time.monotonic() + timeout
    last_seen = time.monotonic()
    stable_since = None
    last_measurement = None
    outcome = "TIMEOUT"
    evidence = {}
    try:
        while not task.done() and time.monotonic() < deadline:
            await asyncio.wait({task}, timeout=.1)
            if task.done():
                break
            snapshot = await observer.person_state()
            kind, current = _observation(snapshot, target)
            state = await robot.read("behavior.state")
            started = state.get("execution_started_ns")
            active = (state.get("name") == "follow_person" and state.get("lifecycle") == "ACTIVE"
                      and type(started) is int and started >= issued_ns)
            if active:
                evidence = {key: state.get(key) for key in ("behavior_id", "mission_id", "execution_started_ns")}
            now = time.monotonic()
            measured = _target_measurement(snapshot, target)
            if measured is not None:
                last_seen = max(last_seen, measured)
            if (active and _near(current, distance, bearing)
                    and current["measurement_ns"] >= state["execution_started_ns"]):
                measured_ns = current["measurement_ns"]
                if stable_since is None or measured_ns - last_measurement > 600_000_000:
                    stable_since = measured_ns
                last_measurement = measured_ns
                if measured_ns - stable_since >= 500_000_000:
                    outcome = "REACHED"
                    break
            elif (current is not None or kind == "LOST" and measured is None
                  or (snapshot.get("processed_image") or {}).get("person_count") == 0
                  or last_measurement is not None and time.monotonic_ns() - last_measurement > 1_000_000_000):
                stable_since = None
            if now - last_seen >= lost_timeout:
                outcome = "TARGET_LOST"
                break
        await _cancel(task)
        terminal = await _phase_end(robot, "follow_person")
        if terminal["lifecycle"] == "COMPLETED":
            outcome = "TIMEOUT"
        stopped_ns = await _stopped(robot)
        evidence["stopped_ns"] = stopped_ns
        # Cancel and stopping can outlive the last measurement. Qualify again
        # while stationary; never greet merely because FP's timer completed.
        fresh_deadline = time.monotonic() + min(1., lost_timeout)
        while True:
            kind, current = _observation(await observer.person_state(), target)
            if outcome != "REACHED":
                break
            if (_near(current, distance, bearing) and current["measurement_ns"] > stopped_ns):
                break
            if time.monotonic() >= fresh_deadline:
                outcome = "TARGET_LOST"
                break
            await asyncio.sleep(.1)
        return outcome, current, evidence
    finally:
        await _cancel(task)


def _record(phases, value):
    phases.append(value)
    # Bounded phase evidence survives a later skill failure, in worker stdout.
    print("patrol_greet: " + json.dumps(value, separators=(",", ":")), flush=True)


async def run(robot, duration_s=240, check_interval_s=30, approach_timeout_s=30,
              target_lost_timeout_s=3, greeting_distance_m=1.85, greeting_bearing_rad=.35,
              max_v_mps=None, max_omega_rad_s=None, capture=True):
    _validate_duration(duration_s)
    _number(check_interval_s, "check_interval_s", .5, 3600)
    _number(approach_timeout_s, "approach_timeout_s", 1, 120)
    _number(target_lost_timeout_s, "target_lost_timeout_s", .5, approach_timeout_s)
    _number(greeting_distance_m, "greeting_distance_m", 1., 2.5)
    _number(greeting_bearing_rad, "greeting_bearing_rad", .05, .6)
    if type(capture) is not bool:
        raise ValueError("capture must be bool")
    parameters = {key: value for key, value in {"max_v_mps": max_v_mps,
        "max_omega_rad_s": max_omega_rad_s}.items() if value is not None}
    remaining = float(duration_s)
    phases, checks = [], {}
    attempted = False
    greeting = None
    async with robot.observe(object_kind="person", ready_timeout_s=15) as observer:
        # A long-lived owner may still serve an older API after a source edit.
        # Detect that before starting any motion rather than recording false gaps.
        _camera_presence(await observer.status())
        while remaining > .001:
            elapsed, detected, evidence = await _patrol(robot, observer, remaining, check_interval_s,
                not attempted, {**parameters, "capture": capture}, checks)
            remaining = max(0., remaining - elapsed)
            _record(phases, {"phase": "PATROL" if not attempted else "RESUME",
                "active_s": elapsed, "behavior_id": evidence.get("behavior_id"),
                "mission_id": evidence.get("mission_id")})
            if not detected:
                break
            attempted = True
            await robot.call("motion.release", navigation=True)
            await robot.call("motion.prepare", following=True)
            acquisition_deadline = time.monotonic() + 3
            person = None
            while person is None and time.monotonic() < acquisition_deadline:
                _, person = _observation(await observer.person_state())
                if person is None:
                    await asyncio.sleep(.1)
            target = None if person is None else person["target"]
            if person is None:
                outcome, proximity, approach_evidence = "TARGET_UNAVAILABLE", None, {}
            else:
                outcome, proximity, approach_evidence = await _approach(robot, observer, person, approach_timeout_s,
                    target_lost_timeout_s, greeting_distance_m, greeting_bearing_rad, parameters)
            _record(phases, {"phase": "APPROACH", "outcome": outcome, "target": target,
                           "proximity": proximity, **approach_evidence})
            if outcome == "REACHED":
                greeting = await robot.skill.invoke("greet")
                if greeting.get("status") not in {"PLAYED", "SIMULATED"}:
                    raise RuntimeError("PATROL_GREETING_FAILED")
                _record(phases, {"phase": "GREET", **greeting})
            await observer.close_person_state()
            await robot.call("motion.release", following=True)
    return {"status": "COMPLETED", "requested_patrol_s": duration_s,
        "active_patrol_s": sum(p["active_s"] for p in phases if "active_s" in p),
        "encounter_attempted": attempted, "greeting": greeting, "checks": checks, "phases": phases}
