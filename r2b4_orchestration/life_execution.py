"""Continuous local robot life using Brain policy and existing capability owners.

Native self-check, memory/environment-qualified activities, observed outcome,
then a fresh decision. No evaluator, fixed demonstration order
or automatic rearm. duration_s bounds a measurement window, not normal life.
"""
import asyncio
import hashlib
import math
from pathlib import Path

from r2b4_orchestration.life_policy import life_parameters


LIFE_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


async def run_life(robot, duration_s=None, activity_s=20, exercise_motion=True, announce=True, observe_environment=True,
                   *, home=False, target=None, return_to_start=False, return_timeout_s=90, person_target=None):
    life_parameters(exercise_motion, activity_s, observe_environment)
    if duration_s is not None and (type(duration_s) not in (int, float)
            or not math.isfinite(duration_s) or not 0 < duration_s <= 3600):
        raise ValueError("duration_s must be None or finite and in (0, 3600]")
    if type(announce) is not bool:
        raise ValueError("announce must be bool")
    if type(return_to_start) is not bool:
        raise ValueError("return_to_start must be bool")
    from .basic_skill_support import seconds
    seconds(return_timeout_s, "return_timeout_s", maximum=180)
    if target is not None and (not isinstance(target, str) or not 0 < len(target) <= 256):
        raise ValueError("entity_id must be a bounded nonempty string")
    started = await robot.call("brain.life.start", exercise_motion=exercise_motion, activity_s=activity_s,
                               observe_environment=observe_environment, announce=announce,
                               program="meet_person" if person_target else "visit_object" if target else "home_life" if home else "hyperactive_life",
                               target=person_target or target)
    try:
        if exercise_motion:
            await robot.call("motion.prepare", navigation=True, capture_mode="full", capture_hz=5)
        return await _run_started_life(robot, started, duration_s, activity_s, exercise_motion, announce,
                                       observe_environment, home, target, return_to_start, return_timeout_s, person_target)
    except BaseException as exc:
        try:
            await asyncio.shield(robot.call("brain.life.abort", execution_id=started["life"]["execution_id"],
                                            reason=type(exc).__name__))
        except (OSError, RuntimeError, TimeoutError):
            pass  # The parent invocation's terminal cleanup remains authoritative.
        raise


async def _run_started_life(robot, started, duration_s, activity_s, exercise_motion, announce,
                             observe_environment, home, target, return_to_start, return_timeout_s, person_target=None):
    from .home_photos import HomeVisitPhotos
    photos = HomeVisitPhotos(robot, started["skill_run_id"]) if home else None

    async def optional_speech(text, timeout_s=15):
        try:
            return await robot.hri.speak(text, timeout_s=timeout_s)
        except (OSError, RuntimeError, TimeoutError):
            pass  # Incidental audio cannot fail the ongoing physical task.

    async def watch_environment():
        while True:
            try:
                async with robot.objects() as objects:
                    while True:
                        state = await objects.snapshot()
                        if state.get("error"):
                            break
                        await asyncio.sleep(.1)
            except (OSError, RuntimeError):
                # The host records the actual owner failure. Releasing this
                # demand lets the existing lifecycle owner recover; the next
                # session must provide new observations and track identities.
                pass
            await asyncio.sleep(2)

    async def activity():
        # Only repeat a read-only non-dispatch receipt. A failed request or a
        # selected activity is never replayed, and this wait consumes the
        # existing work/closing window rather than starting a new one.
        try:
            async with asyncio.timeout(3):
                while True:
                    choice = await robot.call("brain.life.next")
                    if choice.get("status") != "WAITING":
                        break
                    await asyncio.sleep(.2)
        except TimeoutError as exc:
            raise TimeoutError("LIFE_STATUS_WAIT_TIMEOUT") from exc
        async def execute():
            if choice["wait_s"]:
                await asyncio.sleep(choice["wait_s"])
            if home and choice["skill"] == "speak":
                # Naming is also a semantic result. The host independently
                # records audio delivery, including disabled/unavailable HRI.
                if announce:
                    return await optional_speech(**choice["parameters"])
                return None
            if choice["skill"] == "ask_person_name":
                try:
                    return await robot.skill.invoke(choice["skill"], **choice["parameters"])
                except (OSError, RuntimeError, TimeoutError) as exc:
                    if not str(exc).startswith(("HRI_", "RuntimeError:HRI_")):
                        raise
                    return {"status": "UNAVAILABLE"}
            return await robot.skill.invoke(choice["skill"], **choice["parameters"])
        if photos is not None:
            photos.request(choice)
        with robot.activity_scope(choice["activity_id"]):
            work = [asyncio.create_task(execute())]
            if announce and choice.get("speech") and choice["skill"] != "speak":
                work.append(asyncio.create_task(optional_speech(choice["speech"])))
        visual_audio = None
        yielded = False
        before_dispatch = False
        target_timeout = "PLACE_LOCALIZATION_TIMEOUT:" + str(choice["parameters"].get("entity_id"))
        try:
            # Speech is a separate owned audio request, never a motion preempt.
            while True:
                _, pending = await asyncio.wait(work, timeout=.25, return_when=asyncio.ALL_COMPLETED)
                # Surface a child's failure before asking for a plan change.
                for task in work:
                    if task.done():
                        task.result()
                if not pending:
                    break
                if choice["skill"] not in {"measure_sensors", "observe_objects", "speak"}:
                    review = await robot.call("brain.life.review", activity_id=choice["activity_id"],
                        speech_available=announce and all(task.done() for task in work[1:])
                            and (visual_audio is None or visual_audio.done()))
                    if review["status"] == "YIELD":
                        yielded = True
                        before_dispatch = review.get("before_dispatch") is True
                        break
                    if review.get("speech"):
                        with robot.activity_scope(choice["activity_id"]):
                            visual_audio = asyncio.create_task(optional_speech(review["speech"]))
        except TimeoutError as exc:
            if choice["skill"] != "approach_object" or str(exc) != target_timeout:
                raise
            # A waiting child is not an outcome owner. Ask the host whether
            # this original target really disappeared before any dispatch.
            review = await robot.call("brain.life.review", activity_id=choice["activity_id"])
            if review["status"] != "YIELD" or review.get("before_dispatch") is not True:
                raise
            yielded, before_dispatch = True, True
        except RuntimeError as exc:
            # Only the host can qualify a failed original behavior and its STOP.
            # Error text from a worker is never recovery evidence.
            prefixes = {"room_cruise": "ROOM_CRUISE_FAILED:",
                        "search_person": "BEHAVIOR_FAILED:",
                        "approach_person": "PERSON_APPROACH_FAILED:",
                        "go_to_place": "PLACE_NAVIGATION_FAILED:", "approach_object": "PLACE_NAVIGATION_FAILED:"}
            if not str(exc).startswith(prefixes.get(choice["skill"], "\0")):
                raise exc
            await robot.call("brain.life.blocked", activity_id=choice["activity_id"])
            if announce:
                await optional_speech("Most nem tudlak biztonságosan megszólítani. Folytatom a feladatomat."
                    if choice["skill"] == "approach_person" else
                    "Ez a kísérlet nem sikerült. Új érzékelési ellenőrzés után más lehetőséget keresek.")
            return
        finally:
            cleanup_tasks = [*work, *([visual_audio] if visual_audio is not None else [])]
            for task in cleanup_tasks:
                if not task.done():
                    task.cancel()
            cleanup = await asyncio.gather(*cleanup_tasks, return_exceptions=True)
            if yielded:
                # The host revokes the behavior before replying YIELD. A child
                # can observe that cancellation before this task cancels it.
                # These terminal reports still require brain.life.yield's
                # independent behavior identity and fresh canonical STOP proof.
                cancelled_child = {
                    "room_cruise": "ROOM_CRUISE_CANCELLED:LIFE_REPLAN",
                    "follow_person": "FOLLOW_PERSON_CANCELLED:LIFE_REPLAN",
                    "search_person": "BEHAVIOR_FAILED:LIFE_REPLAN",
                    "go_to_place": "PLACE_NAVIGATION_CANCELLED:LIFE_REPLAN",
                    "approach_object": "PLACE_NAVIGATION_CANCELLED:LIFE_REPLAN",
                    "approach_person": "PERSON_APPROACH_FAILED:LIFE_REPLAN",
                }.get(choice["skill"])
                for index, result in enumerate(cleanup):
                    if isinstance(result, BaseException) and not isinstance(result, asyncio.CancelledError):
                        if index == 0 and isinstance(result, RuntimeError) and str(result) == cancelled_child:
                            continue
                        if (index == 0 and before_dispatch and choice["skill"] == "approach_object"
                                and isinstance(result, TimeoutError) and str(result) == target_timeout):
                            continue
                        if (index == 0 and before_dispatch and isinstance(result, RuntimeError)
                                and str(result).removeprefix("RuntimeError:") == "LIFE_ACTIVITY_REQUEST_REVOKED"):
                            continue  # The host fenced this child's late dispatch.
                        raise RuntimeError("LIFE_CHILD_CLEANUP_FAILED") from result
        if yielded:
            await robot.call("brain.life.yield", activity_id=choice["activity_id"])
            if announce and choice["skill"] == "approach_person":
                await optional_speech("Most elvesztettelek szem elől. Folytatom a feladatomat.")
            if announce and not home:
                await optional_speech("Új helyzetet észleltem. Módosítom a tervemet.")
            return
        return await robot.call("brain.life.complete", activity_id=choice["activity_id"])

    failure = None
    async with asyncio.TaskGroup() as tasks:
        observer = tasks.create_task(watch_environment()) if observe_environment else None
        try:
            # Preparation and the actual native self-check do not consume the life window.
            await activity()
            if announce:
                await optional_speech("A helyi érzékelési önellenőrzés kész. " +
                    ("Ellenőrzöm a navigációt, majd felfedezek." if exercise_motion else "Álló helyzetben figyelem az érzékelőimet."))
            async with asyncio.timeout(90):
                while True:
                    ready = await robot.call("brain.life.ready")
                    if ready["status"] == "READY":
                        break
                    await asyncio.sleep(.2)
            window = asyncio.timeout(duration_s)
            try:
                async with window:
                    while True:
                        completed = await activity()
                        if target and completed and completed["life"].get("home_visits_completed"):
                            break
                        if person_target and completed and completed["life"].get("activity", {}).get("type") == "home_person_close":
                            break
            except TimeoutError:
                if not window.expired():
                    raise
            # Revoke the motion phase before waiting for background cleanup.
            finished = await robot.call("brain.life.finish")
            if photos is not None:
                photos.close()
            if observer is not None:
                # Object discovery belongs to the work window. Revoke this
                # demand before reporting/return; the existing owners release
                # unused vision/Following compute without touching other peers.
                observer.cancel()
                try:
                    await observer
                except asyncio.CancelledError:
                    pass
                observer = None
            if target and not finished["life"].get("home_visits_completed"):
                raise RuntimeError("OBJECT_VISIT_NOT_COMPLETED")
            if person_target and not finished["life"].get("person_encounter"):
                raise RuntimeError("PERSON_ENCOUNTER_NOT_COMPLETED")
            if home:
                # The same reusable skill can recall an older run after restart.
                # The policy records outcomes; this SDK procedure renders them.
                report = await robot.skill.invoke("report_home_run", run_id=started["skill_run_id"], announce=announce)
            elif announce:
                summary = finished["life"].get("summary") or {"completed": 0, "blocked": 0}
                await optional_speech("Az önálló életablak véget ért. "
                    f"{summary['completed']} tevékenységet fejeztem be, "
                    f"{summary['blocked']} kísérlet akadályba ütközött. A mozgást leállítottam." +
                    (" A környezeti megfigyelés közben nem volt folyamatos." if
                     (finished["life"].get("communication") or {}).get("environment_was_degraded") else ""))
            if home and return_to_start:
                await robot.call("brain.life.close", timeout_s=return_timeout_s)
                async with asyncio.timeout(return_timeout_s + 5):
                    while True:
                        closed = await activity()
                        if closed and closed["life"].get("return_outcome"):
                            finished = closed
                            break
        except Exception as exc:
            failure = exc
        finally:
            if photos is not None:
                photos.close()
            if observer is not None:
                observer.cancel()
    if failure is not None:
        raise failure
    return {"status": "COMPLETED", "reason": "OBJECT_VISIT_COMPLETED" if target else "HOME_WORK_WINDOW_ENDED" if home else "MEASUREMENT_WINDOW_ENDED",
            "goal_id": started["goal_id"], "goal_satisfaction": "UNASSESSED",
            **({"scope": "OBJECT_VISIT" if target else "H0_H1_H3_H4_RETURN" if return_to_start else "H0_H1_H3",
                "origin": ready["origin"], "return": finished["life"].get("return_outcome"),
                "visits_completed": finished["life"].get("home_visits_completed", 0),
                "visits_announced": finished["life"].get("home_visits_announced", 0),
                "report": report,
                "person_encounter": finished["life"].get("person_encounter"),
                "photos": photos.snapshot(),
                "summary": finished["life"].get("summary", {})} if home else {})}
