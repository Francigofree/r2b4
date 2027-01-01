"""HOME: owner-verified object visits, factual report and bounded return.

An optional local factual report uses the World-owned visit ledger.
Fresh person encounters take precedence over object work. Person-directed
closing reports remain a separate roadmap slice.
Normal work-window expiry admits return; STOP/failure never does.
"""


async def run(robot, duration_s=300, activity_s=60, announce=True, return_to_start=True, return_timeout_s=90):
    if duration_s is None:
        raise ValueError("home_life requires a bounded work window")
    from r2b4_orchestration.life_execution import run_life
    from r2b4_orchestration.basic_skill_support import seconds
    seconds(return_timeout_s, "return_timeout_s", maximum=180)
    if type(return_to_start) is not bool:
        raise ValueError("return_to_start must be bool")
    return await run_life(robot, duration_s, activity_s, True, announce, True,
                          program=Program(return_to_start, return_timeout_s))


import math
from r2b4_orchestration.person_interaction import fresh_people
from r2b4_orchestration.object_names import object_name

def choose_home_person(life, now):
    if not life.get("announce", True) or life.get("requested_target") or life.get("closing"):
        return None
    encounters = (life.get("memory_context") or {}).get("home_encounters", ())
    if len(encounters) >= 16:
        return None
    people = [p for p in fresh_people(life, now)
        if (not life.get("requested_person") or p["track_id"] == life["requested_person"])
        and not any(e["target_track_id"] == p["track_id"] for e in encounters)]
    if not people:
        return None
    person = min(people, key=lambda p: (p.get("distance_m", float("inf")), p["track_id"]))
    from r2b4_orchestration.skill_tasks import recipe_owner
    return recipe_owner("meet_person").offer(person)

def home_person_interest(life, now):
    """Remember a brief sighting for task cancellation, never for motion admission."""
    if life.get("mode") != "home":
        return None
    offer = choose_home_person(life, now)
    if offer is not None:
        return offer
    pending = life.get("person_attention")
    if (life.get("mode") != "home" or not life.get("announce", True) or life.get("closing")
            or life.get("requested_target") or not pending
            or not 0 <= now-pending["target_evidence"]["measurement_time_ns"] < 2_000_000_000):
        return None
    attempts = (life.get("memory_context") or {}).get("home_encounters", ())
    return None if any(a["target_track_id"] == pending["target"] for a in attempts) else pending

def visual_speech(life, now):
    communication, env = life.get("communication") or {}, life.get("environment") or {}
    pending = communication.get("visual_pending") or {}
    if (life.get("mode") != "home" or not life.get("announce", True)
            or len(communication.get("visual_attempted", ())) >= 16
            or now < communication.get("visual_retry_after_ns", 0)
            or pending and now-pending["requested_ns"] < (20_000_000_000 if pending.get("job_id") else 2_000_000_000)
            or env.get("state") != "OBSERVING"
            or type(env.get("observed_monotonic_ns")) is not int
            or not 0 <= now-env["observed_monotonic_ns"] < 500_000_000):
        return None
    for obj in env.get("visual_objects", ()):
        if (obj["label"] not in communication.get("visual_attempted", ())
                and 0 <= now-obj["image_measurement_ns"] < 500_000_000
                and all(obj[key] == env.get(key) for key in ("tracker_generation", "vision_generation"))):
            text = "Az imént ezt a tárgyat láttam: " + object_name(obj["label"]) + "."
            if not obj["range_known"]:
                text += " A távolságát nem tudtam meghatározni."
            return {"text": text, "observation": obj}
    return None

def choose_home_object(life, now):
    """One instance per run; position continuity conservatively joins changed IDs.

    The existing object owner qualifies stability. Ambiguous nearby associations
    are withheld instead of being promoted into new persistent identities.
    The run ledger is a World fact, not a second mutable list in the worker.
    """
    from r2b4_orchestration.object_memory import visit_candidates
    candidates = visit_candidates(life.get("memory_context") or {}, life.get("environment") or {},
                                  now, life.get("requested_target"))
    if not candidates:
        return None
    obj = min(candidates, key=lambda row: (row["distance_m"], row["entity_id"]))
    from r2b4_orchestration.skill_tasks import recipe_owner
    return recipe_owner("visit_object").offer(obj)


class Program:
    name = "home_life"

    def __init__(self, return_to_start=True, return_timeout_s=90):
        self.return_to_start, self.return_timeout_s = return_to_start, return_timeout_s
        self.photos = None
        self.report = None

    def started(self, robot, started):
        from r2b4_orchestration.home_photos import HomeVisitPhotos
        self.photos = HomeVisitPhotos(robot, started["skill_run_id"])

    def selected(self, choice):
        self.photos.request(choice)

    def release(self):
        if self.photos is not None:
            self.photos.close()

    @staticmethod
    def ready_message(exercise_motion):
        return "A helyi érzékelési önellenőrzés kész. Ellenőrzöm a navigációt, majd felfedezek."

    @staticmethod
    def yield_message():
        return None

    async def finish(self, robot, started, finished, ready, activity, announce, speak):
        import asyncio
        self.report = await robot.skill.invoke("report_home_run", run_id=started["skill_run_id"], announce=announce)
        if self.return_to_start:
            await robot.call("brain.life.close", timeout_s=self.return_timeout_s)
            async with asyncio.timeout(self.return_timeout_s+5):
                while True:
                    closed = await activity()
                    if closed and closed["life"].get("return_outcome"):
                        return closed
        return finished

    def result(self, started, finished, ready):
        return {"status": "COMPLETED", "reason": "HOME_WORK_WINDOW_ENDED", "goal_id": started["goal_id"],
            "goal_satisfaction": "UNASSESSED", "scope": "H0_H1_H3_H4_RETURN" if self.return_to_start else "H0_H1_H3",
            "origin": ready["origin"], "return": finished["life"].get("return_outcome"),
            "visits_completed": finished["life"].get("home_visits_completed", 0),
            "visits_announced": finished["life"].get("home_visits_announced", 0),
            "report": self.report, "person_encounter": finished["life"].get("person_encounter"),
            "photos": self.photos.snapshot(), "summary": finished["life"].get("summary", {})}

    mode = "home"
    requires_origin = True

    @staticmethod
    def choose(life, now):
        if life.get("closing"):
            return {"type": "home_return", "skill": "return_to_origin",
                "parameters": {"timeout_s": life["return_timeout_s"]}, "wait_s": 0,
                "speech": "A munkát lezártam. Visszatérek a kezdőhelyemre és az eredeti irányomba.",
                "purpose": "Return to this invocation's qualified full starting pose."}
        return choose_home_person(life, now) or choose_home_object(life, now) or {
            "type": "exploration", "skill": "room_cruise", "parameters": {"duration_s": life["activity_s"]},
            "wait_s": 0, "speech": "Új, felkereshető tárgyat keresek.",
            "purpose": "Find a fresh stationary object using the existing exploration owner."}

    priority = staticmethod(home_person_interest)
    @staticmethod
    def visual_speech(life, now):
        return visual_speech(life, now) if (life.get("activity") or {}).get("skill") == "room_cruise" else None

    @staticmethod
    def communicate(activity, life, now):
        from robot_skills.hyperactive_life import communicate_activity
        return communicate_activity(activity, life, now)

    @staticmethod
    def interruption(life, activity, now):
        priority = home_person_interest(life, now)
        if activity["skill"] == "room_cruise":
            priority = priority or choose_home_object(life, now)
            if priority is not None:
                return ("PERSON_PRIORITY" if priority["type"] == "home_person_encounter" else "HOME_OBJECT_AVAILABLE"), priority
        if (activity["type"] not in {"home_person_encounter", "home_person_name", "home_person_close"}
                and not life.get("suspended_plan") and priority is not None):
            return "PERSON_PRIORITY", priority
        return None, priority

    @staticmethod
    def recipe(activity, life):
        from r2b4_orchestration.task_graph import TaskGraph, TaskNode, TaskNodeKind
        env = life.get("environment") or {}
        stamp, now = env.get("observed_monotonic_ns"), life.get("decision_time_ns")
        inspect = (life.get("observe_environment") and env.get("state") == "OBSERVING"
                   and type(stamp) is int and type(now) is int and 0 <= now-stamp < 500_000_000
                   and activity["skill"] in {"approach_object", "go_to_place", "room_cruise"})
        nodes = [TaskNode("act", TaskNodeKind.ACTION, action="skill." + activity["skill"],
            parameters=activity["parameters"], target_entity_id=activity.get("target"),
            timeout_s=120, on_success="inspect" if inspect else None)]
        if inspect:
            nodes.append(TaskNode("inspect", TaskNodeKind.ACTION, action="skill.observe_objects",
                parameters={"timeout_s": 5}, timeout_s=10,
                target_entity_id=activity.get("target") if activity["skill"] == "approach_object" else None))
        return TaskGraph(tuple(nodes), "act", constraints=(("life_objective", activity),),
            method_id="life." + activity["type"], method_version="1",
            learning_snapshot_id=(life.get("memory_context") or {}).get("learning", {}).get("snapshot_id"),
            planning_world_revision=(life.get("memory_context") or {}).get("revision"))

    @staticmethod
    def bind(original, node, life, now):
        activity = {**original, "parameters": dict(node.parameters), "skill": node.action.removeprefix("skill.")}
        target = node.target_entity_id
        memory = life.get("memory_context") or {}
        if activity["skill"] == "observe_objects":
            env = life.get("environment") or {}
            stamp = env.get("observed_monotonic_ns")
            if (env.get("state") != "OBSERVING" or type(stamp) is not int
                    or not 0 <= now-stamp < 500_000_000):
                return None, "OBSERVATION_CAPABILITY_UNAVAILABLE"
            activity["parameters"]["after_ns"] = now
            if target and (original.get("target_evidence") or {}).get("track_id"):
                activity["parameters"]["target_id"] = original["target_evidence"]["track_id"]
        if target and original["skill"] in {"go_to_place", "approach_object", "observe_objects"}:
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
        if node.node_id == "inspect":
            targeted = target is not None
            activity.update(type="object_inspection" if targeted else "environment_survey", target=target,
                target_evidence=activity.get("target_evidence") if targeted else None, wait_s=0,
                purpose=("Verify the approached object with a new camera/LiDAR observation." if targeted else
                         "Inspect the environment from the reached viewpoint with new camera/LiDAR evidence."),
                speech=("Megvizsgálom ezt a tárgyat: " + object_name(activity["target_evidence"].get("label")) + ".")
                    if targeted else "Megfigyelem a környezetet az új nézőpontból.")
        return activity, None
    detailed_people = True

    @staticmethod
    def observe_audio(life, activity, action, parameters, result, activity_id, now):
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
                communication["visual_retry_after_ns"] = now+2_000_000_000
                changed = True
            if (result.get("job_id") and result["job_id"] == pending.get("job_id")
                    and result.get("status") in {"PLAYED", "FAILED", "TIMEOUT", "CANCELLED"}):
                if result["status"] == "PLAYED":
                    communication["visual_names"] = [*communication.get("visual_names", ()), pending["observation"]["label"]]
                    communication["visual_last_played"] = {**pending, "status": "PLAYED", "played_ns": now}
                communication.pop("visual_pending", None)
                communication["visual_retry_after_ns"] = now+2_000_000_000
                changed = True
            if changed:
                life["communication"] = communication
                return "HOME_VISUAL_NAME_PLAYED" if result.get("status") == "PLAYED" else "HOME_VISUAL_AUDIO_OBSERVED"
        return None

    @staticmethod
    def finish_host(ctx, life):
        fact = ctx.world.read(ctx.ledger_entity, "visits")
        attempts = list(fact.to_jsonable()["value"].get("attempts", ())) if fact.observation else []
        event = ctx.world.observe(ctx.ledger_entity, "summary",
            {"run_id": ctx.run_id, "goal_id": ctx.goal_id, "phase": life["phase"],
             "attempt_count": len(attempts), "visits_completed": life.get("home_visits_completed", 0),
             "visits_announced": life.get("home_visits_announced", 0)},
            domain="task_experience", measurement_time_ns=ctx.clock_ns(), confidence=1,
            source="life.home")
        if not event.accepted:
            raise RuntimeError("HOME_RUN_MEMORY_REJECTED")

    @staticmethod
    def begin_closing(life, origin, timeout_s, now):
        if (life["phase"] != "WINDOW_ENDED" or life.get("program") != "home_life"
                or origin is None or life.get("closing")):
            raise RuntimeError("HOME_CLOSING_NOT_ADMITTED")
        life.update(phase="READY", closing=True, return_timeout_s=timeout_s,
                    closing_deadline_ns=now + int(timeout_s * 1e9))

    @staticmethod
    def observe_scene(life, scene, environment, now, ready):
        from r2b4_orchestration.object_observation import visual_objects
        environment["visual_objects"] = visual_objects(scene, now) if ready else []
        offer = choose_home_person({**life, "environment": environment}, now)
        if offer is not None:
            life["person_attention"] = offer

    fresh_priority = staticmethod(choose_home_person)

    @staticmethod
    def is_priority(objective):
        return objective.get("task_skill") == "meet_person"

    @staticmethod
    def suspends(reason):
        return reason == "PERSON_PRIORITY"

    @staticmethod
    def augment_memory(ctx, memory, now):
        from r2b4_orchestration.skill_tasks import recipe_owner
        recipe_owner("visit_object").augment_memory(ctx, memory, now)
        recipe_owner("meet_person").augment_memory(ctx, memory, now)

    @staticmethod
    def node_completed(life, activity, evidence):
        if activity["skill"] == "return_to_origin":
            life["return_outcome"] = evidence
            return "CLOSED"
        return "READY"

    @staticmethod
    def bind_action(goal, life, action, params, now):
        name = params.get("name") if action == "behavior.start" else action.removeprefix("behavior.")
        if action.startswith("behavior.") and name == "return_to_origin":
            if any(key.startswith("origin") for key in params):
                raise ValueError("origin is resolved by the policy goal owner")
            if not life.get("closing") or life["activity"]["skill"] != "return_to_origin":
                raise RuntimeError("HOME_RETURN_NOT_SELECTED")
            if goal.origin is None:
                raise RuntimeError("GOAL_ORIGIN_UNAVAILABLE")
            params.update({"origin_"+key: value for key, value in goal.origin.to_jsonable().items()})
            remaining = (life["closing_deadline_ns"]-now)/1e9
            if remaining <= 0:
                raise RuntimeError("HOME_CLOSING_DEADLINE_EXPIRED")
            params["max_duration_s"] = min(params.get("max_duration_s", 300.), remaining)
            params["session_watchdog_s"] = min(params.get("session_watchdog_s", remaining), remaining)
        return params
