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


from collections.abc import Mapping
import uuid
from .life_policy import (LifePolicy, LIFE_PROGRAMS, HOME_PROGRAMS, policy_identity,
                          require_current_sources, choose_home_person, home_person_interest,
                          visual_speech, choose_home_object, choose_opportunity)
from .behavior_system import BehaviorLifecycle
from .task_graph import TaskGraph
from .object_names import object_name
from .spatial_service import spatial_opportunities
from .person_interaction import fresh_people
from .measurements import measurement_evidence
from .object_observation import qualify_scene, inspection_evidence, visual_objects
from .skill_tasks import TaskCapabilities, task_owner, task_state

def runtime_evidence(status, now):
    """Qualify the current owner without granting positive motion admission."""
    stamp = status.get("monotonic_ns") if isinstance(status, Mapping) else None
    if type(stamp) is not int or not 0 <= now - stamp < 500_000_000:
        raise RuntimeError("LIFE_STATUS_STALE")
    if status.get("state") != "RUNNING" or status.get("fault_layer"):
        raise RuntimeError("LIFE_RUNTIME_FAULT")
    decision, reason = status.get("safety_decision"), status.get("safety_reason")
    generation = ((status.get("estimate") or {}).get("localization_quality") or {}).get("generation")
    return {"monotonic_ns": stamp, "safety_decision": decision, "safety_reason": reason,
            "generation": generation}

def require_ready(status, now):
    evidence = runtime_evidence(status, now)
    decision, reason = evidence["safety_decision"], evidence["safety_reason"]
    if decision != "ALLOW" and not (decision == "STOP" and reason == "NOT_ACTIVE"):
        raise RuntimeError("LIFE_SAFETY_STOP:" + str(reason))
    return evidence

def navigation_readiness(status):
    """Consume the same localization capability contract as canonical Nav2 admission."""
    from r2b4_motion.contracts import LocalizationQuality, LocalizationRequirement, QualityState
    estimate = status.get("estimate") or {}
    fields = dict(estimate.get("localization_quality") or {})
    try:
        fields.pop("__type__", None)
        for key in ("local_translation", "heading", "global_position"):
            fields[key] = QualityState(fields[key])
        quality = LocalizationQuality(**fields)
        ready = (quality.supports(LocalizationRequirement(True, True, True))
                 and estimate.get("map_to_odom") is not None
                 and (estimate.get("local_pose") or estimate).get("frame_id") == "R2B4_ODOM_LOCAL")
    except (KeyError, TypeError, ValueError):
        ready = False
    return {"ready": ready, "reason": None if ready else "NAV2_LOCALIZATION_HOLD"}

def plan_activity(graph, node_id, life, now):
    """Rebind an objective's next node to current knowledge, never old motor rights."""
    node = graph.node(node_id)
    original = graph.to_jsonable()["constraints"]["life_objective"]
    activity = {**original, "parameters": dict(node.parameters), "skill": node.action.removeprefix("skill.")}
    target = node.target_entity_id
    memory = life.get("memory_context") or {}
    if original["type"] == "home_person_encounter":
        if activity["skill"] == "speak":
            note = life.get("person_encounter") or {}
            activity.update(type="home_person_close", parameters={"timeout_s": 12, "text":
                ("Örülök, hogy megismertelek, "+note["name"]+". Folytatom a feladatomat." if note.get("name") else
                 "Rendben, nem baj, ha most nem beszélgetünk. Folytatom a feladatomat.")})
            activity.pop("speech", None)
            return activity, None
        current = next((p for p in fresh_people(life, now) if p["track_id"] == target), None)
        previous = original["target_evidence"]
        if current is None or any(current.get(k) != previous.get(k) for k in (
                "tracker_generation", "vision_generation", "odometry_bridge_generation",
                "odometry_source_session_id", "odometry_source_pid", "odometry_generation")):
            return None, "PERSON_TARGET_LOST"
        activity["target_evidence"] = current
        if activity["skill"] == "ask_person_name":
            activity.update(type="home_person_name")
            activity.pop("speech", None)
        return activity, None
    if activity["skill"] == "observe_objects":
        env = life.get("environment") or {}
        stamp = env.get("observed_monotonic_ns")
        if (env.get("state") != "OBSERVING" or type(stamp) is not int
                or not 0 <= now-stamp < 500_000_000):
            return None, "OBSERVATION_CAPABILITY_UNAVAILABLE"
        activity["parameters"]["after_ns"] = now
        if target and (original.get("target_evidence") or {}).get("track_id"):
            activity["parameters"]["target_id"] = original["target_evidence"]["track_id"]
    navigation_target = (original.get("target_evidence") or {}).get("navigation_target")
    if original["type"] == "home_object_visit" and navigation_target:
        current = next((row for row in memory.get("object_landmarks", ())
                        if row["entity_id"] == navigation_target["entity_id"]), None)
        if activity["skill"] == "speak":
            current = None  # Naming consumes the admitted inspection, never new motion rights.
        elif (current is None or current.get("validity_scope") != navigation_target["validity_scope"]
                or ((navigation_target.get("validity_scope") or {}).get("map_revision") is None
                    and current.get("odometry_epoch") != navigation_target.get("odometry_epoch"))):
            return None, "TARGET_KNOWLEDGE_CHANGED"
        if current and math.hypot(current["x_m"]-navigation_target["x_m"], current["y_m"]-navigation_target["y_m"]) > .6:
            return None, "OBJECT_LOCATION_CHANGED"
        if activity["skill"] == "observe_objects":
            activity["parameters"].pop("target_id", None)
            activity["parameters"]["settle_s"] = 1.2
    elif target and original["skill"] in {"go_to_place", "approach_object", "observe_objects"}:
        bucket = "places" if original["skill"] == "go_to_place" else "objects"
        current = next((row for row in memory.get(bucket, ()) if row["entity_id"] == target), None)
        previous = original.get("target_evidence") or {}
        if current is None or any(current.get(k) != previous.get(k) for k in ("map_id", "map_revision")):
            return None, "TARGET_KNOWLEDGE_CHANGED"
        if previous.get("kind") == "live" and any(current.get(k) != previous.get(k) for k in
                ("track_id", "label", "tracker_generation", "vision_generation", "odometry_epoch")):
            return None, "OBJECT_SOURCE_CHANGED"
        if original["type"] == "home_object_visit" and current.get("stationary") is not True:
            return None, "OBJECT_NO_LONGER_STATIONARY"
        if (bucket == "objects" and all(type(row.get(k)) in (int, float)
                for row in (current, previous) for k in ("x_m", "y_m"))
                and math.hypot(current["x_m"]-previous["x_m"], current["y_m"]-previous["y_m"]) > .25):
            return None, "OBJECT_LOCATION_CHANGED"
        activity["target_evidence"] = current
        if activity["skill"] == "observe_objects":
            env = life.get("environment") or {}
            stamp = env.get("observed_monotonic_ns")
            if (env.get("state") != "OBSERVING" or type(stamp) is not int
                    or not 0 <= now-stamp < 500_000_000
                    or current.get("track_id") not in env.get("fresh_object_ids", ())):
                return None, "INSPECTION_TARGET_NOT_VISIBLE"
    if activity["skill"] == "follow_person":
        person = next((p for p in fresh_people(life, now) if p["track_id"] == target), None)
        if person is None:
            return None, "PERSON_NO_LONGER_VISIBLE"
        previous = original.get("target_evidence") or {}
        if any(person.get(k) != previous.get(k) for k in (
                "vision_generation", "tracker_generation", "odometry_bridge_generation", "odometry_source_session_id",
                "odometry_source_pid", "odometry_generation")):
            return None, "PERSON_SOURCE_CHANGED"
        activity["target_evidence"] = person
    if original["type"] == "home_object_visit":
        activity["speech"] = None  # Only the name node speaks the verified label.
        if node.node_id == "name":
            activity.update(type="home_object_named", purpose="Name the newly reobserved object and retain its visit result.")
        elif node.node_id == "inspect":
            activity.update(type="home_object_inspection", purpose="Reobserve the exact approached object with fresh source-bound evidence.")
        return activity, None
    if node.node_id == "inspect":
        targeted = target is not None
        activity.update(type="object_inspection" if targeted else "environment_survey", target=target,
            target_evidence=activity.get("target_evidence") if targeted else None, wait_s=0,
            purpose=("Verify the approached object with a new camera/LiDAR observation." if targeted else
                     "Inspect the environment from the reached viewpoint with new camera/LiDAR evidence."),
            speech=("Megvizsgálom ezt a tárgyat: " + object_name(activity["target_evidence"].get("label")) + ".")
                if targeted else "Megfigyelem a környezetet az új nézőpontból.")
    return activity, None

class LifeExecution:
    """LIFE/HOME decisions and outcome interpretation on the Brain's single goal.

    This owner has no goal registry, cursor, worker or positive motion authority.
    Completed inputs come from the existing capability owners; the shared SDK
    worker still executes every selected skill.
    """

    def __init__(self, brain, *, spatial=None, object_memory=None, person_identity=None, persist=None,
                 evidence=None, invocation_valid=None, stop_motion=None, localization_search=None):
        self.policy = LifePolicy()
        self.brain = brain
        self.robot, self.behaviors, self.memory = brain.robot, brain.behaviors, brain.memory
        self.clock_ns = brain.clock_ns
        self.spatial, self.object_memory = spatial, object_memory
        self.person_identity = person_identity
        self.persist = persist
        self.evidence = evidence or (lambda *args, **kwargs: None)
        self.invocation_valid = invocation_valid or (lambda run_id: True)
        self.stop_motion = stop_motion
        self.localization_search = localization_search or (lambda: None)

    def _require_invocation(self, run_id):
        if not self.invocation_valid(run_id):
            raise RuntimeError("SKILL_INVOCATION_REVOKED")

    def start_life(self, run_id, source_hash, *, exercise_motion=True, activity_s=20, observe_environment=False,
                   skill="hyperactive_life", announce=True, program=None, target=None):
        config = {**life_parameters(exercise_motion, activity_s, observe_environment), **policy_identity()}
        if type(announce) is not bool:
            raise ValueError("announce must be bool")
        config["announce"] = announce
        program = program or skill
        if program not in LIFE_PROGRAMS:
            raise ValueError("unknown life skill")
        if program == "visit_object":
            if not isinstance(target, str) or not 0 < len(target) <= 256:
                raise ValueError("visit_object requires a bounded entity_id")
            config["requested_target"] = target
        elif program == "meet_person":
            if not isinstance(target, str) or not target.startswith("person-") or len(target) > 256:
                raise ValueError("meet_person requires a current target_track_id")
            config["requested_person"] = target
        elif target is not None:
            raise ValueError("target is only valid for visit_object")
        config["program"] = program
        if program in HOME_PROGRAMS:
            if not exercise_motion or not observe_environment:
                raise ValueError("HOME requires navigation and observation")
            config.update(mode="home", run_id=run_id)
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal()
            if (goal is not None and goal.skill_run_id == run_id and goal.life
                    and dict(goal.life).get("phase") not in {"WINDOW_ENDED", "CLOSED", "ABORTED"}):
                raise RuntimeError("LIFE_ALREADY_STARTED")
            life = {**config, "phase": "READY", "started_ns": self.clock_ns(), "activity": None,
                    "execution_id": uuid.uuid4().hex}
            return self.brain.begin_policy_goal(run_id, source_hash, skill, life).to_jsonable()

    def next_life_activity(self, run_id, status=None, memory_context=None):
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            if life["phase"] != "READY":
                raise RuntimeError("LIFE_ACTIVITY_STILL_PENDING")
            if life.get("mode") == "home" and life.get("sensor_evidence") and not life.get("autonomous_started_ns"):
                raise RuntimeError("HOME_START_NOT_READY")
            now = self.clock_ns()
            if life.get("closing") and now >= life["closing_deadline_ns"]:
                raise RuntimeError("HOME_CLOSING_DEADLINE_EXPIRED")
            if life["exercise_motion"] and status is None:
                return {"status": "WAITING", "reason": "LIFE_STATUS_UNAVAILABLE"}
            readiness = require_ready(status, now) if life["exercise_motion"] else None
            if readiness is not None:
                self._life_generation(life, readiness)
            if (readiness is not None and life.get("recovery_generation") is not None
                    and readiness["generation"] != life["recovery_generation"]):
                raise RuntimeError("LIFE_RUNTIME_GENERATION_CHANGED")
            if life["exercise_motion"]:
                life["navigation_readiness"] = navigation_readiness(status)
            if memory_context is not None:
                life["memory_context"] = memory_context
            goal = self._prepare_life_plan(goal, life, now, status=status)
            life["decision_time_ns"] = now
            self.brain.update_policy_goal(goal.goal_id, "LIFE_ACTIVITY_INPUT", life=tuple(sorted(life.items())))
            activity = {**choose_activity(life, now), "activity_id": uuid.uuid4().hex,
                        "selected_ns": now, "readiness": readiness,
                        "world_revision": getattr(self.memory, "revision", None)}
            if activity["skill"] != "measure_sensors":
                if goal.task_graph is None:
                    from .local_task_planner import LocalTaskPlanner
                    graph = LocalTaskPlanner.life_plan({k: v for k, v in activity.items()
                        if k not in {"activity_id", "selected_ns", "readiness", "world_revision"}}, life)
                    life["plan"] = {"plan_id": uuid.uuid4().hex, "revision": 1, "state": "ACTIVE",
                                    "created_ns": now, "generation": readiness["generation"]}
                    goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_CREATED", task_graph=graph,
                        current_node_id=graph.entry, node_started_ns=now, life=tuple(sorted(life.items())))
                activity.update(plan_id=life["plan"]["plan_id"], plan_revision=life["plan"]["revision"],
                                node_id=goal.current_node_id)
            life.update(phase="ACTIVE", activity=activity)
            if activity.get("speech_context"):
                # This records a request, never a claim of audible delivery.
                life["communication"] = activity["speech_context"]
            selected = self.brain.update_policy_goal(goal.goal_id, "LIFE_ACTIVITY_SELECTED",
                life=tuple(sorted(life.items())), reason=activity["purpose"])
            return {**activity, "goal_id": goal.goal_id, "decision_id": selected.decision_id}

    @staticmethod
    def _life_generation(life, readiness):
        generation = readiness.get("generation")
        if type(generation) is not int or generation <= 0:
            raise RuntimeError("LIFE_RUNTIME_GENERATION_UNPROVEN")
        if life.get("runtime_generation", generation) != generation:
            raise RuntimeError("LIFE_RUNTIME_GENERATION_CHANGED")
        life["runtime_generation"] = generation

    def _prepare_life_plan(self, goal, life, now, *, status=None):
        from v3.resident_status import stop_is_acknowledged
        # A camera result can be fresh between two worker reviews. Keep that
        # social interest on the existing goal, but require a new fresh view
        # before creating any approach. READY is an owned phase boundary.
        interest = home_person_interest(life, now)
        if interest is not None and not life.get("recovery_pending"):
            objective = (goal.task_graph.to_jsonable()["constraints"]["life_objective"]
                         if goal.task_graph else {})
            if (goal.task_graph is not None and objective.get("type") != "home_person_encounter"
                    and not life.get("suspended_plan") and stop_is_acknowledged(status)):
                life["suspended_plan"] = {"graph": goal.task_graph.to_jsonable(),
                    "node_id": goal.current_node_id, "plan": life["plan"]}
                life["priority_pending"] = {"requested_ns": now,
                    "observed_ns": interest["target_evidence"]["measurement_time_ns"]}
                life.pop("plan_input", None)
                goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_SUSPENDED", task_graph=None,
                    current_node_id=None, life=tuple(sorted(life.items())), reason="PERSON_PRIORITY")
            if goal.task_graph is None and choose_home_person(life, now) is None:
                life["awaiting_priority_context"] = True
                life.pop("plan_input", None)
                return goal
        else:
            life.pop("awaiting_priority_context", None)
        # A safety observation may temporarily precede the next plan node.
        # It never consumes that node or restores old dispatch permission.
        if goal.task_graph is None and life.get("suspended_plan") and not life.get("recovery_pending"):
            pending = life.get("priority_pending")
            env = life.get("environment") or {}
            stamp = env.get("observed_monotonic_ns")
            if pending and (type(stamp) is not int or stamp < pending["observed_ns"]
                    or not 0 <= now-stamp < 350_000_000 or env.get("state") != "OBSERVING"):
                if now-pending["requested_ns"] < 2_000_000_000:
                    life["awaiting_priority_context"] = True
                    life.pop("plan_input", None)
                    return goal
                life.pop("suspended_plan")
                life.pop("priority_pending")
                life.pop("awaiting_priority_context", None)
                return self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_DISCARDED", life=tuple(sorted(life.items())),
                                    reason="PRIORITY_CONTEXT_UNAVAILABLE")
            life.pop("priority_pending", None)
            life.pop("awaiting_priority_context", None)
            priority = home_person_interest(life, now) if life.get("mode") == "home" else choose_opportunity(life, now)
            if priority is None or priority["type"] not in {"person_interaction", "home_person_encounter"}:
                saved = life.pop("suspended_plan")
                graph = TaskGraph.from_jsonable(saved["graph"])
                _, reason = plan_activity(graph, saved["node_id"], life, now)
                if reason is None and saved["plan"]["generation"] == life.get("runtime_generation"):
                    life["plan"] = {**saved["plan"], "state": "ACTIVE",
                                    "revision": saved["plan"]["revision"] + 1}
                    goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_RESUMED", task_graph=graph,
                        current_node_id=saved["node_id"], node_started_ns=now,
                        life=tuple(sorted(life.items())), reason="FRESH_CONTEXT_REVALIDATED")
                else:
                    goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_DISCARDED", life=tuple(sorted(life.items())),
                        reason=reason or "RUNTIME_GENERATION_CHANGED")
        if goal.task_graph is not None:
            _, reason = plan_activity(goal.task_graph, goal.current_node_id, life, now)
            if reason is not None:
                if life.get("mode") == "home":
                    objective = goal.task_graph.to_jsonable()["constraints"]["life_objective"]
                    if (objective["type"] == "home_person_encounter" and reason == "PERSON_TARGET_LOST"
                            and now-(goal.node_started_ns or now) < 2_000_000_000):
                        life["awaiting_priority_context"] = True
                        life.pop("plan_input", None)
                        return goal  # Already stopped; await a new view for this node.
                    if objective["type"] == "home_object_visit":
                        self._remember_home_attempt(goal, objective, "SKIPPED", {"reason": reason})
                    elif objective["type"] == "home_person_encounter":
                        self._remember_person_attempt(goal, objective, {"status": reason})
                life["plan"] = {**life["plan"], "state": "REVISED", "reason": reason,
                                "revision": life["plan"]["revision"] + 1}
                goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_REVISED", task_graph=None,
                    current_node_id=None, life=tuple(sorted(life.items())), reason=reason)
        if goal.task_graph is not None:
            life["plan_input"] = {"graph": goal.task_graph.to_jsonable(), "node_id": goal.current_node_id}
        else:
            life.pop("plan_input", None)
        return goal

    def review_life_activity(self, run_id, activity_id, status, memory_context, speech_available=False):
        """Request a two-phase yield; only this owner chooses the interruption."""
        from v3.resident_status import stop_is_acknowledged
        if type(speech_available) is not bool:
            raise ValueError("speech_available must be bool")
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life, now = dict(goal.life), self.clock_ns()
            activity = life.get("activity") or {}
            if life["phase"] != "ACTIVE" or activity.get("activity_id") != activity_id:
                raise RuntimeError("LIFE_ACTIVITY_IDENTITY_MISMATCH")
            if life.get("yield_request"):
                return {"status": "YIELD", **life["yield_request"]}
            if not life["exercise_motion"] or goal.task_graph is None:
                return {"status": "CONTINUE"}
            if status is None:
                # Observation loss cannot revise the plan or renew motion.
                # The existing behavior/command keeps its original deadlines.
                return {"status": "CONTINUE", "reason": "LIFE_STATUS_UNAVAILABLE"}
            readiness = runtime_evidence(status, now)
            stopped = readiness["safety_decision"] == "STOP"
            if (readiness["safety_decision"] != "ALLOW"
                    and not (stopped and (readiness["safety_reason"] == "NOT_ACTIVE"
                                         or life.get("mode") == "home"))):
                return {"status": "CONTINUE"}
            # HOME may abandon a held activity for a newly visible object.
            # This requests only cancellation and canonical zero. A new task
            # still needs acknowledged STOP, fresh measurement and require_ready.
            self._life_generation(life, readiness)
            state = self.behaviors.snapshot()
            before_dispatch = (life.get("mode") == "home" and activity["skill"] == "approach_object"
                and activity.get("behavior_id") is None
                and state.lifecycle not in {BehaviorLifecycle.STARTING, BehaviorLifecycle.ACTIVE}
                and stop_is_acknowledged(status))
            if (not before_dispatch and (state.behavior_id != activity.get("behavior_id")
                    or state.lifecycle not in {BehaviorLifecycle.STARTING, BehaviorLifecycle.ACTIVE})
                    or activity["skill"] in {"measure_sensors", "observe_objects"}):
                return {"status": "CONTINUE"}
            life["memory_context"] = memory_context
            # Do not reinterpret a following owner's short prediction/target
            # HOLD as another planner's person-loss recovery.
            reason = None
            if activity["skill"] not in {"follow_person", "approach_person"}:
                _, reason = plan_activity(goal.task_graph, goal.current_node_id, life, now)
            priority = home_person_interest(life, now) if life.get("mode") == "home" else choose_opportunity(life, now)
            if reason is None and life.get("mode") == "home" and activity["skill"] == "room_cruise":
                priority = priority or choose_home_object(life, now)
                if priority is not None:
                    reason = "PERSON_PRIORITY" if priority["type"] == "home_person_encounter" else "HOME_OBJECT_AVAILABLE"
            if (reason is None and activity["type"] not in {"person_interaction", "home_person_encounter", "home_person_name", "home_person_close"}
                    and not life.get("suspended_plan") and priority is not None
                    and priority["type"] in {"person_interaction", "home_person_encounter"}):
                reason = "PERSON_PRIORITY"
            if reason is None:
                speech = visual_speech(life, now) if speech_available and activity["skill"] == "room_cruise" else None
                if speech is not None:
                    communication = dict(life.get("communication") or {})
                    communication["visual_pending"] = {**speech, "activity_id": activity_id, "requested_ns": now}
                    communication["visual_attempted"] = [*communication.get("visual_attempted", ()), speech["observation"]["label"]]
                    life["communication"] = communication
                    self.brain.update_policy_goal(goal.goal_id, "HOME_VISUAL_SPEECH_REQUESTED", life=tuple(sorted(life.items())))
                    return {"status": "CONTINUE", "speech": speech["text"]}
                return {"status": "CONTINUE"}
            life["yield_request"] = {"reason": reason, "requested_ns": now,
                "evidence": priority.get("target_evidence") if reason in {"PERSON_PRIORITY", "HOME_OBJECT_AVAILABLE"} else memory_context,
                "generation": readiness["generation"], "readiness": readiness}
            if before_dispatch:
                life["yield_request"].update(before_dispatch=True,
                    idle_behavior_id=state.behavior_id, idle_behavior_revision=state.revision)
            self.brain.update_policy_goal(goal.goal_id, "LIFE_YIELD_REQUESTED", life=tuple(sorted(life.items())), reason=reason)
            return {"status": "YIELD", **life["yield_request"]}

    def interrupted_life_activity(self, run_id, activity_id, status):
        """Acknowledge cleanup only after the cancelled owner and canonical zero."""
        from v3.resident_status import stop_is_acknowledged
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            activity, request = life.get("activity") or {}, life.get("yield_request")
            if life["phase"] != "ACTIVE" or activity.get("activity_id") != activity_id or not request:
                raise RuntimeError("LIFE_YIELD_IDENTITY_MISMATCH")
            state = self.behaviors.snapshot()
            stopped = require_ready(status, self.clock_ns())
            self._life_generation(life, stopped)
            before_dispatch = request.get("before_dispatch") is True
            binding_invalid = (activity.get("behavior_id") is not None
                or state.lifecycle in {BehaviorLifecycle.STARTING, BehaviorLifecycle.ACTIVE}
                or state.behavior_id != request.get("idle_behavior_id")
                or state.revision != request.get("idle_behavior_revision")) if before_dispatch else (
                    state.behavior_id != activity.get("behavior_id")
                    or state.lifecycle is not BehaviorLifecycle.CANCELLED or state.reason != "LIFE_REPLAN"
                    or state.measurement_time_ns < request["requested_ns"])
            if (binding_invalid or not stop_is_acknowledged(status)
                    or stopped["monotonic_ns"] < max(state.measurement_time_ns or 0, request["requested_ns"])
                    or stopped["generation"] != request["generation"]):
                raise RuntimeError("LIFE_YIELD_STOP_UNPROVEN")
            if request["reason"] == "PERSON_PRIORITY":
                if life.get("suspended_plan"):
                    raise RuntimeError("LIFE_SUSPENDED_PLAN_CONFLICT")
                life["suspended_plan"] = {"graph": goal.task_graph.to_jsonable(),
                    "node_id": goal.current_node_id, "plan": life["plan"]}
                life["priority_pending"] = {"requested_ns": request["requested_ns"],
                    "observed_ns": (life.get("environment") or {}).get("observed_monotonic_ns", 0)}
            life["plan"] = {**life["plan"], "state": "SUSPENDED" if request["reason"] == "PERSON_PRIORITY" else "REVISED",
                            "revision": life["plan"]["revision"] + 1, "reason": request["reason"]}
            outcome = {"behavior_id": None if before_dispatch else state.behavior_id,
                       "mission_id": None if before_dispatch else state.mission_id,
                       "execution_started_ns": None if before_dispatch else state.execution_started_ns,
                       "measurement_time_ns": stopped["monotonic_ns"] if before_dispatch else state.measurement_time_ns,
                       "reason": "NOT_DISPATCHED" if before_dispatch else state.reason,
                       "interruption_reason": request["reason"], "stop_evidence": stopped,
                       "before_dispatch": before_dispatch}
            if (life.get("mode") == "home" and activity["skill"] == "approach_object"
                    and request["reason"] != "PERSON_PRIORITY"):
                self._remember_home_attempt(goal, activity, "SKIPPED", outcome)
            if activity["skill"] == "approach_person":
                self._remember_person_attempt(goal, activity, {"status": request["reason"], **outcome})
            life.pop("yield_request")
            life.pop("plan_input", None)
            life.update(phase="READY", activity={**activity, "outcome": outcome}, recovery_pending=True)
            return self.brain.update_policy_goal(goal.goal_id, "LIFE_ACTIVITY_INTERRUPTED", task_graph=None,
                current_node_id=None, life=tuple(sorted(life.items())), reason=request["reason"]).to_jsonable()

    def ready_life(self, run_id, status=None, search=None, *, origin=None, origin_context=None):
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            if life["phase"] != "READY" or not life.get("sensor_evidence"):
                raise RuntimeError("LIFE_SELF_CHECK_UNPROVEN")
            if life.get("autonomous_started_ns") is not None:
                return {"status": "READY", "autonomous_started_ns": life["autonomous_started_ns"],
                        **({"origin": goal.origin.to_jsonable()} if goal.origin else {})}
            ready = True
            if life["exercise_motion"]:
                if status is None:
                    return {"status": "WAITING", "reason": "LIFE_STATUS_UNAVAILABLE"}
                runtime = require_ready(status, self.clock_ns())
                self._life_generation(life, runtime)
                readiness = navigation_readiness(status)
                life["navigation_readiness"] = readiness
                ready = readiness["ready"]
                if not ready and search and search.get("state") == "FAILED":
                    raise RuntimeError("LIFE_LOCALIZATION_FAILED:" + str(search.get("error")))
            if not ready:
                if life.get("readiness_wait_reason") != "NAV2_LOCALIZATION_HOLD":
                    life["readiness_wait_reason"] = "NAV2_LOCALIZATION_HOLD"
                    self.brain.update_policy_goal(goal.goal_id, "LIFE_READINESS_WAIT", life=tuple(sorted(life.items())))
                return {"status": "WAITING", "reason": "NAV2_LOCALIZATION_HOLD"}
            life.pop("readiness_wait_reason", None)
            if life.get("mode") == "home":
                if origin is None or origin_context is None:
                    raise RuntimeError("HOME_ORIGIN_UNPROVEN")
                if (origin.localization_generation != life.get("runtime_generation")
                        or origin_context.get("localization_generation") != origin.localization_generation
                        or origin_context.get("runtime_pid") != origin.runtime_pid
                        or origin_context.get("clock_epoch") != origin.clock_epoch
                        or origin.clock_epoch != self.memory.clock_epoch):
                    raise RuntimeError("HOME_ORIGIN_CONTEXT_CHANGED")
                life["origin_context"] = origin_context
                goal = self.brain.update_policy_goal(goal.goal_id, "HOME_ORIGIN_CAPTURED", origin=origin,
                                    life=tuple(sorted(life.items())))
            life["autonomous_started_ns"] = self.clock_ns()
            self.brain.update_policy_goal(goal.goal_id, "LIFE_READY", life=tuple(sorted(life.items())))
            return {"status": "READY", "autonomous_started_ns": life["autonomous_started_ns"],
                    **({"origin": goal.origin.to_jsonable()} if goal.origin else {})}

    def life_audio(self, run_id, action, parameters, result, activity_id):
        """Accept only the voice owner's delivery for this name node and job."""
        with self.brain.policy_transaction():
            try:
                goal = self.brain.policy_goal(run_id)
            except RuntimeError:
                return
            life = dict(goal.life)
            activity = life.get("activity") or {}
            if (life["phase"] == "ACTIVE" and activity.get("activity_id") == activity_id
                    and activity.get("type") in {"home_person_name", "home_person_close"}):
                if activity["type"] == "home_person_name":
                    turn = dict(life.get("person_turn") or {})
                    if action == "hri.ask" and result.get("job_id"):
                        people = fresh_people(life, self.clock_ns())
                        selected = activity["target_evidence"]
                        turn = {"job_id": result["job_id"], "status": result.get("status"),
                            "multiple_people": len(people) > 1 or (life.get("environment") or {}).get("person_count", 0) > 1,
                            "clothing": selected.get("clothing_color"), "continuous": turn.get("continuous", True),
                            "started_ns": self.clock_ns()}
                    if result.get("job_id") == turn.get("job_id") and action in {"hri.job", "hri.cancel"}:
                        turn.update(result)
                    life["person_turn"] = turn
                else:
                    life["person_close_audio"] = dict(result)
                self.brain.update_policy_goal(goal.goal_id, "HOME_PERSON_AUDIO_OBSERVED", life=tuple(sorted(life.items())))
                return
            communication = dict(life.get("communication") or {})
            pending = dict(communication.get("visual_pending") or {})
            if (life.get("mode") == "home" and life["phase"] == "ACTIVE"
                    and pending and pending["activity_id"] == activity_id):
                changed = False
                if action == "hri.speak" and parameters.get("text") == pending["text"] and result.get("job_id"):
                    pending["job_id"] = result["job_id"]
                    communication["visual_pending"], changed = pending, True
                if (action == "hri.speak" and parameters.get("text") == pending["text"]
                        and result.get("status") in {"REJECTED", "UNCONFIRMED"}):
                    if result["status"] == "REJECTED":
                        communication["visual_attempted"] = [label for label in communication.get("visual_attempted", ())
                            if label != pending["observation"]["label"]]
                    communication["visual_last_unconfirmed"] = {**pending, **result}
                    communication.pop("visual_pending", None)
                    communication["visual_retry_after_ns"] = self.clock_ns()+2_000_000_000
                    changed = True
                if (result.get("job_id") and result["job_id"] == pending.get("job_id")
                        and result.get("status") in {"PLAYED", "FAILED", "TIMEOUT", "CANCELLED"}):
                    if result["status"] == "PLAYED":
                        communication["visual_names"] = [*communication.get("visual_names", ()), pending["observation"]["label"]]
                        communication["visual_last_played"] = {**pending, "status": "PLAYED", "played_ns": self.clock_ns()}
                    communication.pop("visual_pending", None)
                    communication["visual_retry_after_ns"] = self.clock_ns()+2_000_000_000
                    changed = True
                if changed:
                    life["communication"] = communication
                    self.brain.update_policy_goal(goal.goal_id, "HOME_VISUAL_NAME_PLAYED" if result.get("status") == "PLAYED"
                        else "HOME_VISUAL_AUDIO_OBSERVED", life=tuple(sorted(life.items())))
                    return
            if (life.get("mode") != "home" or life["phase"] != "ACTIVE"
                    or activity.get("skill") != "speak" or activity.get("activity_id") != activity_id):
                return
            if action == "hri.speak" and parameters.get("text") == activity["parameters"]["text"]:
                life["name_audio_job"] = result.get("job_id")
                life.pop("name_audio_played", None)
                life["name_audio_outcome"] = dict(result)
            if (action in {"hri.job", "hri.cancel"} and parameters.get("job_id")
                    and parameters["job_id"] == life.get("name_audio_job")):
                life["name_audio_outcome"] = dict(result)
            if (result.get("job_id") and result["job_id"] == life.get("name_audio_job")
                    and result.get("status") == "PLAYED"):
                life["name_audio_played"] = {"job_id": result["job_id"], "status": "PLAYED"}
            self.brain.update_policy_goal(goal.goal_id, "HOME_NAME_AUDIO_OBSERVED", life=tuple(sorted(life.items())))

    def life_measurement(self, run_id, snapshot, activity_id=None):
        """Consume only a completed native-owner response, never a worker success flag."""
        with self.brain.policy_transaction():
            try:
                goal = self.brain.policy_goal(run_id)
            except RuntimeError:
                return False  # Unrelated consumers retain their own lifecycle.
            life = dict(goal.life)
            activity = life.get("activity")
            if (not activity or activity["skill"] != "measure_sensors" or life["phase"] != "ACTIVE"
                    or activity.get("activity_id") != activity_id):
                return False
            life.pop("pending_sensor_evidence", None)
            try:
                evidence = measurement_evidence(snapshot, self.clock_ns(), activity["selected_ns"])
                previous = life.get("sensor_evidence")
                if previous and any(previous[key] != evidence[key] for key in ("generation", "config_id")):
                    raise RuntimeError("LIFE_SENSOR_EPOCH_CHANGED")
            except RuntimeError as exc:
                life["sensor_error"] = str(exc)
                self.brain.update_policy_goal(goal.goal_id, "LIFE_SENSOR_REJECTED", life=tuple(sorted(life.items())))
                return True
            life.pop("sensor_error", None)
            life["pending_sensor_evidence"] = evidence
            self.brain.update_policy_goal(goal.goal_id, "LIFE_SENSOR_OBSERVED", life=tuple(sorted(life.items())))
            return True

    def life_environment(self, run_id, snapshot=None, error=None, *, visit_target=None):
        """Record background capability state; object knowledge stays in World/Spatial."""
        with self.brain.policy_transaction():
            try:
                goal = self.brain.policy_goal(run_id)
            except RuntimeError:
                return False
            life = dict(goal.life)
            if not life.get("observe_environment") or life["phase"] in {"WINDOW_ENDED", "CLOSED", "ABORTED"}:
                return False
            state = snapshot if isinstance(snapshot, Mapping) else {}
            now = self.clock_ns()
            stamp = state.get("observed_monotonic_ns")
            ready = bool(state.get("running") and state.get("vision_generation") and state.get("odometry_epoch")
                         and type(stamp) is int and 0 <= now-stamp < 500_000_000)
            failure = error or state.get("error")
            objects = [obj for obj in state.get("objects", ())
                if isinstance(obj, Mapping) and isinstance(obj.get("object_id"), str)
                and obj.get("range_status") == "FRESH"
                and type(obj.get("range_scan_ns")) is int and 0 <= now-obj["range_scan_ns"] < 500_000_000
                and type(obj.get("range_valid_until_ns")) is int and now < obj["range_valid_until_ns"]]
            environment = {"state": "DEGRADED" if failure else "OBSERVING" if ready else "STARTING",
                "error": str(failure)[:256] if failure else None,
                "vision_generation": state.get("vision_generation"),
                "tracker_generation": state.get("tracker_generation"),
                "odometry_epoch": state.get("odometry_epoch"),
                "observed_monotonic_ns": state.get("observed_monotonic_ns"),
                "fresh_object_ids": [obj["object_id"] for obj in objects[:32]],
                "world_revision": getattr(self.memory, "revision", None)}
            if life.get("mode") == "home":
                environment["visual_objects"] = visual_objects(state, now) if ready and not failure else []
            from .person_identity import _context, _fresh_tracks, _source_values
            try:
                context, measured, _, tracks = _context(dict(state, schema="R2B4_PERSON_STATE_V1"), now)
                maximum_age = 500_000_000 if life.get("mode") == "home" else 350_000_000
                people = _fresh_tracks(tracks, measured, now, maximum_age, context[0],
                                       observation_max_age_ns=maximum_age)
                environment["people"] = [{"track_id": track["track_id"],
                    "measurement_time_ns": track["measurement_monotonic_ns"],
                    "expires_ns": track["prediction_valid_until_ns"], **_source_values(context),
                    **({**{k: obj.get(k) for obj in state.get("objects", ()) if obj.get("object_id") == track["track_id"]
                       for k in ("clothing_color",)},
                       "x_m": track["x_m"], "y_m": track["y_m"]} if life.get("mode") == "home" else {})}
                    for track in people.values()]
            except ValueError:
                environment["people"] = []
            activity = life.get("activity") or {}
            environment["person_count"] = (state.get("processed_image") or {}).get("person_count", len(environment["people"]))
            offer = choose_home_person({**life, "environment": environment}, now)
            if offer is not None:
                life["person_attention"] = offer
            if life["phase"] == "ACTIVE" and activity.get("type") == "home_person_name" and life.get("person_turn"):
                turn = dict(life["person_turn"])
                from .person_interaction import view, at_conversation_distance, retained_target
                original = activity["target_evidence"]
                ref = {**original, "target_track_id": activity["target"]}
                person_state = dict(state, schema="R2B4_PERSON_STATE_V1")
                current_view = view(ref, person_state, now)
                if ((current_view is None and retained_target(ref, person_state, now) is None)
                        or current_view is not None and not at_conversation_distance(current_view)):
                    turn["continuous"] = False
                if len(environment["people"]) > 1 or environment["person_count"] > 1:
                    turn["multiple_people"] = True
                life["person_turn"] = turn
            if life["phase"] == "ACTIVE" and activity.get("skill") == "observe_objects" and ready and not failure:
                image_ns = (state.get("processed_image") or {}).get("measurement_ns")
                new_objects = [obj for obj in objects
                    if type(obj.get("image_measurement_ns")) is int
                    and activity["selected_ns"] <= obj["image_measurement_ns"] <= now
                    and now-obj["image_measurement_ns"] < 500_000_000
                    and activity["selected_ns"] <= obj["range_scan_ns"]]
                if new_objects or (type(image_ns) is int and activity["selected_ns"] <= image_ns <= now
                                   and now-image_ns < 500_000_000):
                    target = activity.get("target_evidence") or {}
                    source_matches = all(state.get(key) == target.get(key) for key in
                                         ("vision_generation", "tracker_generation", "odometry_epoch"))
                    if target.get("kind") == "last_known":
                        source_matches = bool(visit_target and visit_target.get("landmark_id") == target.get("landmark_id")
                            and all(state.get(key) == visit_target.get(key) for key in
                                    ("vision_generation", "tracker_generation", "odometry_epoch")))
                    observed_id = (visit_target or {}).get("track_id", target.get("track_id"))
                    evidence = {**environment,
                        "activity_id": activity["activity_id"],
                        "image_measurement_ns": image_ns,
                        "target_observed": any(obj.get("object_id") == observed_id
                            and (life.get("mode") != "home" or obj.get("label") == target.get("label")) for obj in new_objects)
                            and (life.get("mode") != "home" or source_matches),
                        "matched_target": visit_target,
                        "objects": [{k: obj.get(k) for k in ("object_id", "label", "range_scan_ns", "image_measurement_ns")}
                                    for obj in new_objects[:16]]}
                    previous = life.get("pending_object_evidence") or {}
                    if previous.get("activity_id") != activity["activity_id"] or not previous.get("target_observed"):
                        life["pending_object_evidence"] = evidence
            life["environment"] = environment
            self.brain.update_policy_goal(goal.goal_id, "LIFE_ENVIRONMENT_OBSERVED", life=tuple(sorted(life.items())),
                reason="BACKGROUND_PERCEPTION_DEGRADED" if failure else "BACKGROUND_PERCEPTION_OBSERVED")
            return True

    def life_behavior(self, run_id, state):
        with self.brain.policy_transaction():
            try:
                goal = self.brain.policy_goal(run_id)
            except RuntimeError:
                return
            life = dict(goal.life)
            activity = life.get("activity")
            names = {"go_to_place": "navigate_place", "approach_object": "navigate_object", "search_person": "search_any_person"}
            if (life["phase"] == "ACTIVE" and activity and names.get(activity["skill"], activity["skill"]) == state.name
                    and state.started_ns is not None and state.started_ns >= activity["selected_ns"]
                    and activity.get("behavior_id") != state.behavior_id):
                life["activity"] = {**activity, "behavior_id": state.behavior_id}
                self.brain.update_policy_goal(goal.goal_id, "LIFE_BEHAVIOR_BOUND", life=tuple(sorted(life.items())))

    def complete_life_activity(self, run_id, activity_id):
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            activity = life.get("activity")
            if life["phase"] != "ACTIVE" or not activity or activity["activity_id"] != activity_id:
                raise RuntimeError("LIFE_ACTIVITY_IDENTITY_MISMATCH")
            if life.get("yield_request"):
                raise RuntimeError("LIFE_ACTIVITY_YIELD_PENDING")
            if self.clock_ns() < activity["selected_ns"] + int(activity["wait_s"] * 1e9):
                raise RuntimeError("LIFE_OBSERVATION_INTERVAL_UNPROVEN")
            if activity["skill"] == "measure_sensors":
                evidence = life.pop("pending_sensor_evidence", None)
                if evidence is None:
                    raise RuntimeError(life.get("sensor_error", "LIFE_SENSOR_COMPLETION_UNPROVEN"))
                # Revalidate original source times at completion, not just receipt.
                measurement_evidence({"schema": "R2B4_MEASUREMENTS_V1", "state": "AVAILABLE",
                    **evidence, "devices": [{**row, "valid": True, "state": "FRESH"}
                                              for row in evidence["devices"]]},
                    self.clock_ns(), activity["selected_ns"])
                life["sensor_evidence"] = evidence
                life.pop("recovery_pending", None)
            elif activity["skill"] == "observe_objects":
                evidence = life.pop("pending_object_evidence", None)
                # This is an already admitted inspection result, not a new
                # motion observation. Incidental speech may finish later.
                if evidence is None or evidence.get("activity_id") != activity_id:
                    raise RuntimeError("LIFE_OBJECT_INSPECTION_UNPROVEN")
                if activity.get("target") and not evidence.get("target_observed"):
                    if life.get("mode") == "home":
                        outcome = {"reason": "OBJECT_NOT_REOBSERVED", "inspection": evidence}
                        self._remember_home_attempt(goal, activity, "UNCONFIRMED", outcome)
                        self._remember_life_outcome(goal, life, activity, outcome, "BLOCKED")
                        life.update(phase="READY", activity={**activity, "outcome": outcome})
                        life["plan"] = {**life["plan"], "state": "REVISED", "reason": outcome["reason"]}
                        for key in ("plan_input", "visit_approach", "visit_inspection"):
                            life.pop(key, None)
                        return self.brain.update_policy_goal(goal.goal_id, "HOME_INSPECTION_UNCONFIRMED", task_graph=None,
                            current_node_id=None, life=tuple(sorted(life.items())), reason=outcome["reason"]).to_jsonable()
                    raise RuntimeError("LIFE_OBJECT_TARGET_UNPROVEN")
                if life.get("mode") == "home" and activity.get("target"):
                    matched = evidence.get("matched_target")
                    fact = self.memory.read(matched["entity_id"] if matched else activity["target"], "location")
                    target = activity["target_evidence"]
                    expected = matched if target.get("kind") == "last_known" else target
                    if (fact.observation is None or fact.freshness != "FRESH" or fact.conflicts
                            or expected is None
                            or any(fact.value.get(key) != expected.get(key) for key in
                                   (("label", "tracker_generation", "vision_generation", "odometry_epoch") if matched else
                                    ("track_id", "label", "tracker_generation", "vision_generation", "odometry_epoch")))
                            or fact.observation.validity_scope is None):
                        raise RuntimeError("HOME_OBJECT_LOCATION_UNPROVEN")
                    evidence["location"] = (matched["location"] if matched else
                        {**{key: fact.value.get(key) for key in ("frame_id", "x_m", "y_m")},
                         "measurement_time_ns": fact.observation.measurement_time_ns,
                         "validity_scope": fact.observation.validity_scope.to_jsonable()})
                    life["visit_inspection"] = {"target": activity["target"], "evidence": evidence,
                        "plan_id": activity["plan_id"]}
            elif activity["skill"] == "ask_person_name":
                from .person_interaction import view, at_conversation_distance
                from v3.resident_status import stop_is_acknowledged
                turn = life.pop("person_turn", {})
                ref = {**activity["target_evidence"], "target_track_id": activity["target"]}
                current = self.robot.read("person.state")
                status = self.robot.read("v3.status")
                qualified = (turn.get("continuous") is True and turn.get("microphone_released") is True
                    and turn.get("question_played") is True and stop_is_acknowledged(status)
                    and at_conversation_distance(view(ref, current, self.clock_ns())))
                outcome = ({"HEARD": "ANSWERED", "TIMEOUT": "SILENCE"}.get(turn.get("status"), "AUDIO_UNCONFIRMED")
                           if qualified else "UNCONFIRMED")
                evidence = self.person_identity.remember_encounter(target=ref, person_state=current,
                    run_id=run_id, outcome=outcome, audio=turn)
                life["person_encounter"] = evidence
                self._remember_person_attempt(goal, activity, evidence)
            elif activity.get("type") == "home_person_close":
                evidence = life.pop("person_close_audio", {"status": "UNCONFIRMED"})
            elif activity["skill"] == "speak" and life.get("mode") == "home":
                approach, inspection = life.get("visit_approach") or {}, life.get("visit_inspection") or {}
                evidence = life.pop("name_audio_played", None)
                if any(row.get("target") != activity["target"]
                        or row.get("plan_id") != activity["plan_id"] for row in (approach, inspection)):
                    raise RuntimeError("HOME_VISIT_OUTCOME_UNPROVEN")
                if not life["announce"]:
                    evidence = {"status": "DISABLED"}
                if evidence is None:
                    audio = life.get("name_audio_outcome") or {}
                    if audio.get("status") not in {"REJECTED", "UNCONFIRMED", "FAILED", "TIMEOUT", "CANCELLED"}:
                        raise RuntimeError("HOME_VISIT_AUDIO_OUTCOME_UNPROVEN")
                    evidence = audio
                evidence = {**evidence, "approach": approach["evidence"], "inspection": inspection["evidence"]}
                self._remember_home_attempt(goal, activity, "COMPLETED", evidence)
                life["home_visits_completed"] = life.get("home_visits_completed", 0) + 1
                if evidence["status"] == "PLAYED":
                    life["home_visits_announced"] = life.get("home_visits_announced", 0) + 1
                life.pop("visit_approach", None)
                life.pop("visit_inspection", None)
                life.pop("name_audio_job", None)
                life.pop("name_audio_outcome", None)
            else:
                state = self.behaviors.snapshot()
                if (state.behavior_id != activity.get("behavior_id")
                        or state.lifecycle is not BehaviorLifecycle.COMPLETED):
                    raise RuntimeError("LIFE_BEHAVIOR_COMPLETION_UNPROVEN")
                if activity["skill"] in {"room_cruise", "follow_person"}:
                    if (state.reason != "REQUESTED_DURATION_REACHED" or state.execution_started_ns is None
                            or state.measurement_time_ns-state.execution_started_ns < int(activity["parameters"]["duration_s"]*1e9)):
                        raise RuntimeError("LIFE_BEHAVIOR_COMPLETION_UNPROVEN")
                elif activity["skill"] == "approach_person":
                    from v3.resident_status import stop_is_acknowledged
                    if (dict(state.result).get("arrival_verified") is not True
                            or dict(state.result).get("target_track_id") != activity["target"]
                            or not stop_is_acknowledged(self.robot.read("v3.status"))):
                        raise RuntimeError("PERSON_APPROACH_STOP_UNPROVEN")
                elif activity["skill"] in {"go_to_place", "approach_object"}:
                    if dict(state.result).get("entity_id") != activity["parameters"]["entity_id"]:
                        raise RuntimeError("LIFE_NAVIGATION_TARGET_UNPROVEN")
                    if life.get("mode") == "home" and dict(state.result).get("arrival_verified") is not True:
                        raise RuntimeError("HOME_OBJECT_ARRIVAL_UNPROVEN")
                elif activity["skill"] == "search_person" and state.reason != "PERSON_FOUND":
                    raise RuntimeError("LIFE_PERSON_SEARCH_UNPROVEN")
                elif activity["skill"] == "return_to_origin" and dict(state.result).get("arrival_verified") is not True:
                    raise RuntimeError("HOME_RETURN_ARRIVAL_UNPROVEN")
                evidence = {"behavior_id": state.behavior_id, "mission_id": state.mission_id,
                            "execution_started_ns": state.execution_started_ns,
                            "measurement_time_ns": state.measurement_time_ns, "reason": state.reason}
                if state.result:
                    evidence["result"] = dict(state.result)
                if life.get("mode") == "home" and activity["skill"] == "approach_object":
                    life["visit_approach"] = {"target": activity["target"], "evidence": evidence,
                                              "plan_id": activity["plan_id"]}
                if activity["skill"] == "return_to_origin":
                    life["return_outcome"] = evidence
                if activity["skill"] == "approach_person":
                    self._remember_person_attempt(goal, activity, {"status": "APPROACHED", **evidence})
                    life.pop("person_turn", None)
                    life.pop("person_encounter", None)
                life["consecutive_blocked"] = 0
                life.pop("recovery_generation", None)
            self._remember_life_outcome(goal, life, activity, evidence, "COMPLETED")
            life.update(phase="CLOSED" if activity["skill"] == "return_to_origin" else "READY",
                        activity={**activity, "outcome": evidence})
            goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_ACTIVITY_COMPLETED",
                life=tuple(sorted(life.items())), reason="OWNER_OUTCOME_OBSERVED")
            if activity.get("plan_id"):
                successor = goal.task_graph.node(goal.current_node_id).on_success
                life.pop("plan_input", None)
                if successor is None:
                    life["plan"] = {**life["plan"], "state": "COMPLETED"}
                goal = self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_ADVANCED" if successor else "LIFE_PLAN_COMPLETED",
                    task_graph=goal.task_graph if successor else None, current_node_id=successor,
                    node_started_ns=self.clock_ns() if successor else None, life=tuple(sorted(life.items())))
            return goal.to_jsonable()

    def close_life(self, run_id, timeout_s):
        """Normal HOME window end may enter closing; revocation never does."""
        from .basic_skill_support import seconds
        seconds(timeout_s, maximum=180)
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            if (life["phase"] != "WINDOW_ENDED" or life.get("program") != "home_life"
                    or goal.origin is None or life.get("closing")):
                raise RuntimeError("HOME_CLOSING_NOT_ADMITTED")
            life.update(phase="READY", closing=True, return_timeout_s=timeout_s,
                        closing_deadline_ns=self.clock_ns() + int(timeout_s * 1e9))
            return self.brain.update_policy_goal(goal.goal_id, "HOME_CLOSING_STARTED", life=tuple(sorted(life.items())),
                                reason="NORMAL_WORK_WINDOW_ENDED").to_jsonable()

    def _remember_person_attempt(self, goal, activity, evidence):
        fact = self.memory.read("home:run:"+goal.skill_run_id, "encounters")
        rows = list(fact.to_jsonable()["value"].get("attempts", ())) if fact.observation else []
        rows = [r for r in rows if r["target_track_id"] != activity["target"]]
        note = {"target_track_id": activity["target"], "time_ns": self.clock_ns(),
                "clothing_color": activity["target_evidence"].get("clothing_color"), **evidence}
        event = self.memory.observe("home:run:"+goal.skill_run_id, "encounters", {"attempts": [*rows, note][-16:]},
            domain="task_experience", measurement_time_ns=self.clock_ns(), confidence=1., source="life.home")
        if not event.accepted:
            raise RuntimeError("HOME_ENCOUNTER_MEMORY_REJECTED")

    def _remember_home_attempt(self, goal, activity, status, evidence):
        """World owns the run ledger and semantic note; Brain owns the cursor."""
        target = activity.get("target_evidence") or {}
        if not target or target.get("kind") not in {"live", "last_known"}:
            return
        fact = self.memory.read("home:run:" + goal.skill_run_id, "visits")
        attempts = list(fact.to_jsonable()["value"].get("attempts", ())) if fact.observation else []
        if len(attempts) >= 16:
            raise RuntimeError("HOME_VISIT_LEDGER_FULL")
        stamp = self.clock_ns()
        note = {"run_id": goal.skill_run_id, "target": activity["target"], "label": target["label"],
                "landmark_id": target.get("landmark_id") or (target.get("navigation_target") or {}).get("entity_id"),
                "x_m": target["x_m"], "y_m": target["y_m"], "scope": home_object_scope(target),
                "status": status, "reason": evidence.get("interruption_reason") or evidence.get("reason"), "time_ns": stamp}
        if status == "COMPLETED":
            note["announcement"] = {key: evidence[key] for key in ("status", "job_id", "error") if key in evidence}
        event = self.memory.observe("home:run:" + goal.skill_run_id, "visits", {"attempts": attempts + [note]},
            domain="task_experience", measurement_time_ns=stamp, confidence=1, source="life.home")
        if not event.accepted:
            raise RuntimeError("HOME_VISIT_MEMORY_REJECTED")
        if status == "COMPLETED":
            from .object_names import object_name
            location = evidence["inspection"]["location"]
            event = self.memory.observe(note["landmark_id"] or activity["target"], "home_visit", dict(note,
                name_hu=object_name(target["label"]),
                **{key: location[key] for key in ("frame_id", "x_m", "y_m")},
                object_measurement_ns=location["measurement_time_ns"],
                motion_authority=False, evidence=evidence), domain="object_identity",
                measurement_time_ns=stamp, confidence=1, source="life.home",
                validity_scope=ValidityScope.from_jsonable(location["validity_scope"]))
            if not event.accepted:
                raise RuntimeError("HOME_VISIT_NOTE_REJECTED")

    def _remember_life_outcome(self, goal, life, activity, evidence, status):
        if activity["skill"] == "measure_sensors":
            return
        summary = dict(life.get("summary") or {"completed": 0, "blocked": 0})
        summary["completed" if status == "COMPLETED" else "blocked"] += 1
        life["summary"] = summary
        fact = self.memory.read("life:experience", "activities")
        episodes = list(fact.to_jsonable().get("value", {}).get("episodes", ())) if fact.observation else []
        episode = {"type": activity["type"], "target": activity.get("target"),
            "status": status, "time_ns": self.clock_ns(), "clock_epoch": self.memory.clock_epoch,
            "activity_id": activity["activity_id"], "reason": evidence.get("reason"),
            "target_observed": evidence.get("target_observed")}
        event = self.memory.observe("life:experience", "activities", {"episodes": (episodes+[episode])[-16:]},
            domain="task_experience", measurement_time_ns=episode["time_ns"], confidence=1,
            source="life.policy", lineage=(f"goal:{goal.goal_id}", f"activity:{activity['activity_id']}",
                                          f"decision:{goal.decision_id}"))
        life["experience_revision"] = event.world_revision

    def blocked_life_activity(self, run_id, activity_id, status):
        """Recover a bounded ordinary activity failure after canonical release.

        The worker supplies only its activity ID. Owner faults, stale status,
        cancellation and unknown failures never grant another attempt.
        """
        from v3.resident_status import stop_is_acknowledged
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            activity = life.get("activity")
            if (life["phase"] != "ACTIVE" or not activity
                    or activity["activity_id"] != activity_id):
                raise RuntimeError("LIFE_ACTIVITY_IDENTITY_MISMATCH")
            if life.get("yield_request"):
                raise RuntimeError("LIFE_ACTIVITY_YIELD_PENDING")
            state = self.behaviors.snapshot()
            allowed = {"room_cruise": {"REQUESTED_EXECUTION_UNPROVEN"},
                       "search_person": {"SEARCH_VIEWS_EXHAUSTED"},
                       "go_to_place": {"NO_PATH", "NAV2_FAILED", "NAVIGATION_STALLED", "DURATION_LIMIT"},
                       "approach_object": {"NO_PATH", "NAV2_FAILED", "NAVIGATION_STALLED", "DURATION_LIMIT",
                                           "OBJECT_TARGET_UNAVAILABLE", "OBJECT_ARRIVAL_TOLERANCE_NOT_MET"},
                       "approach_person": {"PERSON_TARGET_LOST", "PERSON_TARGET_MOVED", "PERSON_PERSONAL_SPACE",
                                           "PERSON_SOURCE_CHANGED", "PERSON_ARRIVAL_UNCONFIRMED", "NO_PATH", "NAV2_FAILED", "DURATION_LIMIT"}}
            if (state.behavior_id != activity.get("behavior_id") or state.lifecycle is not BehaviorLifecycle.FAILED
                    or state.reason not in allowed.get(activity["skill"], ())
                    or state.started_ns is None or state.started_ns < activity["selected_ns"]):
                raise RuntimeError("LIFE_BLOCKED_OUTCOME_UNPROVEN")
            if activity["skill"] == "room_cruise" and (not state.completion_on_duration
                    or type(state.requested_duration_ns) is not int or state.requested_duration_ns <= 0
                    or state.requested_duration_ns != int(activity["parameters"]["duration_s"]*1e9)
                    or type(state.deadline_ns) is not int or state.measurement_time_ns < state.deadline_ns
                    or state.execution_started_ns is not None
                        and state.measurement_time_ns < state.execution_started_ns + state.requested_duration_ns):
                raise RuntimeError("LIFE_BLOCKED_OUTCOME_UNPROVEN")
            if (activity["skill"] in {"go_to_place", "approach_object"}
                    and dict(state.parameters).get("entity_id") != activity["parameters"].get("entity_id")):
                raise RuntimeError("LIFE_BLOCKED_TARGET_UNPROVEN")
            stopped = require_ready(status, self.clock_ns())
            generation = activity["readiness"].get("generation")
            if (not stop_is_acknowledged(status)
                    or stopped["monotonic_ns"] < state.measurement_time_ns
                    or type(generation) is not int or generation <= 0
                    or stopped["generation"] != generation):
                raise RuntimeError("LIFE_BLOCKED_STOP_UNPROVEN")
            if life.get("consecutive_blocked", 0) >= 3:
                raise RuntimeError("LIFE_RECOVERY_EXHAUSTED")
            outcome = {"behavior_id": state.behavior_id, "mission_id": state.mission_id,
                "execution_started_ns": state.execution_started_ns,
                "measurement_time_ns": state.measurement_time_ns, "reason": state.reason,
                "stop_evidence": stopped}
            self._remember_life_outcome(goal, life, activity, outcome, "BLOCKED")
            if life.get("mode") == "home" and activity["skill"] == "approach_object":
                self._remember_home_attempt(goal, activity, "BLOCKED", outcome)
            if activity["skill"] == "approach_person":
                self._remember_person_attempt(goal, activity, {"status": "BLOCKED", **outcome})
            life.update(phase="READY", activity={**activity, "outcome": outcome},
                recovery_pending=True, recovery_generation=generation,
                consecutive_blocked=life.get("consecutive_blocked", 0) + 1)
            self.brain.update_policy_goal(goal.goal_id, "LIFE_ACTIVITY_BLOCKED",
                life=tuple(sorted(life.items())), reason=state.reason)
            life.pop("plan_input", None)
            life["plan"] = {**life["plan"], "state": "REVISED", "reason": state.reason,
                            "revision": life["plan"]["revision"] + 1}
            return self.brain.update_policy_goal(goal.goal_id, "LIFE_PLAN_REVISED", task_graph=None,
                current_node_id=None, life=tuple(sorted(life.items())), reason=state.reason).to_jsonable()

    def finish_life(self, run_id, *, aborted=False):
        with self.brain.policy_transaction():
            goal = self.brain.policy_goal(run_id)
            life = dict(goal.life)
            if life["phase"] in {"CLOSED", "ABORTED"}:
                return goal.to_jsonable()
            if aborted and life.get("closing") and not life.get("return_outcome"):
                life["return_outcome"] = {"status": "FAILED", "reason": "CLOSING_ABORTED"}
            life["phase"] = "ABORTED" if aborted else "WINDOW_ENDED"
            if life.get("mode") == "home":
                fact = self.memory.read("home:run:" + run_id, "visits")
                attempts = list(fact.to_jsonable()["value"].get("attempts", ())) if fact.observation else []
                event = self.memory.observe("home:run:" + run_id, "summary",
                    {"run_id": run_id, "goal_id": goal.goal_id, "phase": life["phase"],
                     "attempt_count": len(attempts), "visits_completed": life.get("home_visits_completed", 0),
                     "visits_announced": life.get("home_visits_announced", 0)},
                    domain="task_experience", measurement_time_ns=self.clock_ns(), confidence=1,
                    source="life.home")
                if not event.accepted:
                    raise RuntimeError("HOME_RUN_MEMORY_REJECTED")
            for key in ("suspended_plan", "plan_input", "yield_request", "priority_pending", "awaiting_priority_context"):
                life.pop(key, None)
            return self.brain.update_policy_goal(goal.goal_id, "LIFE_ABORTED" if aborted else "LIFE_WINDOW_ENDED",
                task_graph=None, current_node_id=None,
                life=tuple(sorted(life.items())), reason="EXECUTION_ABORTED" if aborted else "MEASUREMENT_WINDOW_ENDED").to_jsonable()


    def _read_life_status(self, run_id, action):
        try:
            return self.robot.read("v3.status")
        except (OSError, RuntimeError) as exc:
            # A passive status writer can miss a publication deadline while
            # native control continues. Absence is never readiness or STOP
            # evidence; only the non-dispatching read/review paths may wait.
            self.evidence("life_status_gap", {"run_id": run_id, "action": action,
                "error": type(exc).__name__ + ":" + str(exc)[:256]})
            return None

    def request(self, run_id, action, params, invocation):
        # A policy request has the same revocable invocation as its child skills.
        # The worker cannot provide readiness, outcomes or another owner's ID.
        if action == "brain.life.start":
            if set(params) - {"exercise_motion", "activity_s", "observe_environment", "announce", "program", "target"}:
                raise ValueError("unknown life parameters")
            require_current_sources()
            with self.brain.policy_transaction():
                self._require_invocation(run_id)
                return self.start_life(run_id, invocation.get("source_hash"),
                    skill=invocation["name"], **params)
        home = dict(self.brain.policy_goal(run_id).life).get("mode") == "home"
        if action in {"brain.life.next", "brain.life.ready"}:
            if params:
                raise ValueError("life.next accepts no parameters")
            goal = self.brain.policy_goal(run_id)
            status = self._read_life_status(run_id, action) if dict(goal.life)["exercise_motion"] else None
            origin = origin_context = origin_runtime = None
            if action == "brain.life.ready" and home and goal.origin is None:
                if status is not None and navigation_readiness(status)["ready"] and dict(goal.life).get("sensor_evidence"):
                    from .goal_origin import capture_goal_origin
                    try:
                        origin = capture_goal_origin(self.robot, self.clock_ns, frame_id="R2B4_BOOT_ROBOT_MAP")
                    except ValueError as exc:
                        if str(exc) != "GOAL_ORIGIN_MAP_CONTEXT_UNQUALIFIED":
                            raise
                        # The native status may recover before Spatial's next
                        # completed context. Wait within H0's existing budget;
                        # no origin, work clock or positive command exists yet.
                        self.evidence("life_input", {"run_id": run_id, "action": action, "status": status})
                        return {"status": "WAITING", "reason": str(exc)}
                    origin_context = self.spatial.qualify_run_origin(origin)
                    self.evidence("home_origin", {"run_id": run_id,
                        "origin": origin.to_jsonable(), "context": origin_context})
                    # Capturing the origin includes canonical STOP, which
                    # may wait. Read readiness after that work, preserving
                    # the original origin and its completed pose context.
                    status = self.robot.read("v3.status")
                    origin_runtime = self.robot.read("operator.status")
            self.evidence("life_input", {"run_id": run_id, "action": action, "status": status})
            if origin is not None and (origin_runtime.get("runtime_running") is not True
                    or origin_runtime.get("runtime_pid") != origin.runtime_pid
                    or origin_runtime.get("capture_mode") != origin.capture_mode
                    or origin_runtime.get("capture_hz") != origin.capture_hz):
                raise RuntimeError("HOME_ORIGIN_RUNTIME_CHANGED")
            memory = (self.memory_context(run_id, remember_anchor=True, status=status)
                      if action == "brain.life.next" and (status is not None or not dict(goal.life)["exercise_motion"])
                      else None)
            with self.brain.policy_transaction():
                self._require_invocation(run_id)
                if action == "brain.life.ready":
                    return self.ready_life(run_id, status, self.localization_search(),
                        origin=origin, origin_context=origin_context)

                choice = self.next_life_activity(run_id, status, memory)
                return choice
        if action in {"brain.life.review", "brain.life.yield"}:
            if ("activity_id" not in params or set(params) - ({"activity_id", "speech_available"}
                    if action == "brain.life.review" else {"activity_id"})):
                raise ValueError("life review/yield requires activity_id")
            status = (self._read_life_status(run_id, action) if action == "brain.life.review"
                      else self.robot.read("v3.status"))
            self.evidence("life_input", {"run_id": run_id, "action": action,
                "activity_id": params["activity_id"], "status": status,
                **({"speech_available": params.get("speech_available", False)}
                   if action == "brain.life.review" else {})})
            memory = self.memory_context(run_id) if action == "brain.life.review" and status is not None else None
            with self.brain.policy_transaction():
                self._require_invocation(run_id)
                if action == "brain.life.yield":
                    return self.interrupted_life_activity(run_id, status=status, **params)

                result = self.review_life_activity(run_id, status=status, memory_context=memory, **params)
            if result["status"] == "YIELD":
                # The pending-yield marker closes positive admission before
                # revocation. Child cleanup is acknowledged separately.
                self.behaviors.revoke("LIFE_REPLAN")
                self.robot.stop()
            return result
        if action in {"brain.life.complete", "brain.life.blocked"}:
            if set(params) != {"activity_id"}:
                raise ValueError("life outcome requires activity_id")
            status = None
            if action == "brain.life.blocked":
                status = self.robot.read("v3.status")
                self.evidence("life_input", {"run_id": run_id, "action": action,
                    "activity_id": params["activity_id"], "status": status})
            with self.brain.policy_transaction():
                self._require_invocation(run_id)
                if action == "brain.life.blocked":
                    return self.blocked_life_activity(run_id, status=status, **params)
                result = self.complete_life_activity(run_id, **params)
            activity = result["life"].get("activity") or {}
            if home and activity.get("type") in {"home_object_named", "home_person_name", "home_person_encounter"}:
                self.spatial.sync_world()
                if not self.persist(force=True):
                    raise RuntimeError("HOME_VISIT_MEMORY_NOT_DURABLE")
                result["durability"] = "SAVED"
            return result
        if action == "brain.life.close":
            if set(params) != {"timeout_s"}:
                raise ValueError("life.close requires timeout_s")
            with self.brain.policy_transaction():
                self._require_invocation(run_id)
                return self.close_life(run_id, params["timeout_s"])
        aborted = action == "brain.life.abort"
        if aborted:
            if (set(params) != {"execution_id", "reason"}
                    or params["execution_id"] != dict(self.brain.policy_goal(run_id).life).get("execution_id")):
                raise RuntimeError("LIFE_EXECUTION_IDENTITY_MISMATCH")
        elif params:
            raise ValueError("life.finish accepts no parameters")
        if self.stop_motion is not None:
            self.stop_motion(run_id, "LIFE_WINDOW_ENDED")
        with self.brain.policy_transaction():
            self._require_invocation(run_id)
            result = self.finish_life(run_id, aborted=aborted)
        if home and not self.persist(force=True):
            raise RuntimeError("HOME_RUN_MEMORY_NOT_DURABLE")
        return result

    def memory_context(self, run_id, *, remember_anchor=False, status=None):
        """One shared decision/review view from the existing memory owners."""
        from .spatial_service import SpatialQuery
        from .outcome_learning import read_learning_snapshot
        from v3.resident_status import stop_is_acknowledged
        life = dict(self.brain.policy_goal(run_id).life)
        spatial = self.spatial.query(SpatialQuery(require_current=True, limit=64)).to_jsonable()
        context = self.spatial.context_snapshot()
        now = self.clock_ns()
        memory = spatial_opportunities(spatial, context, now)
        fact = self.memory.read("life:experience", "activities")
        memory.update(clock_epoch=self.memory.clock_epoch,
            episodes=fact.to_jsonable()["value"].get("episodes", []) if fact.observation else [])
        if life.get("mode") == "home":
            fact_home = self.memory.read("home:run:" + run_id, "visits")
            memory["home_attempts"] = fact_home.to_jsonable()["value"].get("attempts", []) if fact_home.observation else []
            encounters = self.memory.read("home:run:"+run_id, "encounters")
            memory["home_encounters"] = encounters.to_jsonable()["value"].get("attempts", []) if encounters.observation else []
            for obj in memory["objects"]:
                obj["stationary"] = self.object_memory.stationary_track(obj, now)
        learned = read_learning_snapshot(self.memory)
        memory["learning"] = {"snapshot_id": learned.snapshot_id, "methods": learned.methods}
        if (remember_anchor and life.get("mode") != "home" and life.get("autonomous_started_ns")
                and memory["qualified"] and life["exercise_motion"] and stop_is_acknowledged(status)):
            pose = context["global_pose"]
            stamp = context.get("status_time_ns")
            if (type(stamp) is int and 0 <= now-stamp < 500_000_000
                    and not any(p["distance_m"] < .75 for p in memory["places"])
                    and not spatial.get("truncated")):
                self._require_invocation(run_id)
                key = (context["persistent_map"]["map_id"], round(pose["x_m"]), round(pose["y_m"]))
                identifier = "place:life:"+hashlib.sha256(repr(key).encode()).hexdigest()[:16]
                anchor = self.spatial.remember_place(entity_id=identifier,
                    name="Önállóan megjegyzett hely", request_id=identifier)
                self.evidence("life_place", {"run_id": run_id, "place": anchor, "context": context})
                spatial = self.spatial.query(SpatialQuery(require_current=True, limit=64)).to_jsonable()
                memory.update(spatial_opportunities(spatial, context, self.clock_ns()))
        self.evidence("life_memory_input", {"run_id": run_id, "spatial": spatial,
            "context": context, "experience": fact.to_jsonable()})
        return memory

    def observe_environment(self, run_id, snapshot):
        visit_target = None
        try:
            life = dict(self.brain.policy_goal(run_id).life)
            activity = life.get("activity") or {}
            if activity.get("type") == "home_object_inspection":
                visit_target = self.object_memory.visit_target(activity.get("target_evidence") or {})
        except RuntimeError:
            return
        if self.life_environment(run_id, snapshot, visit_target=visit_target):
            self.evidence("life_perception", {"run_id": run_id, "snapshot": snapshot,
                "visit_target": visit_target})

    def bind_skill_action(self, run_id, action, parameters, *, activity_id=None):
        """Fence task dispatch and bind owned origin; never grant motor authority."""
        params = dict(parameters)
        if not action.startswith(("v3.command.", "operator.", "behavior.", "motion.")):
            return params
        with self.brain.policy_transaction():
            primary = self.brain.policy_goal()
            if primary and primary.skill_run_id == run_id and primary.life:
                # Unlike an unbound state read, this also rejects a terminal goal.
                goal = self.brain.policy_goal(run_id)
                life = dict(goal.life)
                activity = life.get("activity") or {}
                preparing = (action == "motion.prepare" and activity_id is None
                             and life["phase"] == "READY" and not activity)
                if (life.get("closing") and self.clock_ns() >= life["closing_deadline_ns"]
                        and action != "behavior.cancel"):
                    raise RuntimeError("HOME_CLOSING_DEADLINE_EXPIRED")
                if not preparing and (activity_id != activity.get("activity_id") or activity_id is None
                        or life["phase"] != "ACTIVE"
                        or life.get("yield_request") and action != "behavior.cancel"):
                    raise RuntimeError("LIFE_ACTIVITY_REQUEST_REVOKED")
            name = params.get("name") if action == "behavior.start" else action.removeprefix("behavior.")
            if action.startswith("behavior.") and name == "return_to_origin":
                if any(key.startswith("origin") for key in params):
                    raise ValueError("origin is resolved by the policy goal owner")
                goal = self.brain.policy_goal(run_id)
                life = dict(goal.life)
                if not life.get("closing") or life["activity"]["skill"] != "return_to_origin":
                    raise RuntimeError("HOME_RETURN_NOT_SELECTED")
                if goal.origin is None:
                    raise RuntimeError("GOAL_ORIGIN_UNAVAILABLE")
                params.update({"origin_" + key: value for key, value in goal.origin.to_jsonable().items()})
                remaining = (life["closing_deadline_ns"] - self.clock_ns()) / 1e9
                if remaining <= 0:
                    raise RuntimeError("HOME_CLOSING_DEADLINE_EXPIRED")
                params["max_duration_s"] = min(params.get("max_duration_s", 300.0), remaining)
                params["session_watchdog_s"] = min(params.get("session_watchdog_s", remaining), remaining)
        return params
