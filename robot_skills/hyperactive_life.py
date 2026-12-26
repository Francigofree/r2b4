"""Continuous local robot life using Brain policy and existing capability owners.

S1: native self-check, context-qualified exploration or stationary sensor watch,
observed outcome, then a fresh decision. No evaluator, fixed demonstration order
or automatic rearm. duration_s bounds a measurement window, not normal life.
"""
import asyncio
import math

from r2b4_orchestration.life_policy import life_parameters


async def run(robot, duration_s=None, activity_s=20, exercise_motion=True, announce=True, observe_environment=True):
    life_parameters(exercise_motion, activity_s, observe_environment)
    if duration_s is not None and (type(duration_s) not in (int, float)
            or not math.isfinite(duration_s) or not 0 < duration_s <= 3600):
        raise ValueError("duration_s must be None or finite and in (0, 3600]")
    if type(announce) is not bool:
        raise ValueError("announce must be bool")
    if announce and (await robot.read("hri.state")).get("available") is not True:
        raise RuntimeError("HRI_VOICE_SERVICE_UNAVAILABLE")
    if exercise_motion:
        await robot.call("motion.prepare", navigation=True, capture_mode="full", capture_hz=5)
    started = await robot.call("brain.life.start", exercise_motion=exercise_motion, activity_s=activity_s,
                               observe_environment=observe_environment)

    async def watch_environment():
        try:
            async with robot.objects() as objects:
                while True:
                    state = await objects.snapshot()
                    if state.get("error"):
                        return  # The host records degradation; navigation owns its own health.
                    await asyncio.sleep(.5)
        except (OSError, RuntimeError):
            # The host records the actual owner failure. Optional perception
            # cannot revoke a healthy independent navigation capability.
            return

    async def activity():
        choice = await robot.call("brain.life.next")
        if choice["wait_s"]:
            await asyncio.sleep(choice["wait_s"])
        try:
            await robot.skill.invoke(choice["skill"], **choice["parameters"])
        except RuntimeError as exc:
            if (choice["skill"] != "room_cruise"
                    or str(exc) != "ROOM_CRUISE_FAILED:REQUESTED_EXECUTION_UNPROVEN"):
                raise
            # Only the host's bound terminal behavior and newer canonical STOP
            # can classify this outcome. Cancellation and faults still abort.
            await robot.call("brain.life.blocked", activity_id=choice["activity_id"])
            return
        await robot.call("brain.life.complete", activity_id=choice["activity_id"])

    failure = None
    async with asyncio.TaskGroup() as tasks:
        observer = tasks.create_task(watch_environment()) if observe_environment else None
        try:
            # Preparation and the actual native self-check do not consume the life window.
            await activity()
            if announce:
                await robot.hri.speak("A helyi érzékelési önellenőrzés kész. " +
                    ("Ellenőrzöm a navigációt, majd felfedezek." if exercise_motion else "Álló helyzetben figyelem az érzékelőimet."))
            async with asyncio.timeout(90):
                while (await robot.call("brain.life.ready"))["status"] != "READY":
                    await asyncio.sleep(.2)
            window = asyncio.timeout(duration_s)
            try:
                async with window:
                    while True:
                        await activity()
            except TimeoutError:
                if not window.expired():
                    raise
            # Revoke the motion phase before waiting for background cleanup.
            await robot.call("brain.life.finish")
        except Exception as exc:
            failure = exc
        finally:
            if observer is not None:
                observer.cancel()
    if failure is not None:
        raise failure
    return {"status": "COMPLETED", "reason": "MEASUREMENT_WINDOW_ENDED",
            "goal_id": started["goal_id"], "goal_satisfaction": "UNASSESSED"}
