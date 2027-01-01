"""Continuous local life through the shared SDK/Brain lifecycle."""


async def run(robot, duration_s=None, activity_s=20, exercise_motion=True, announce=True, observe_environment=True):
    from r2b4_orchestration.life_execution import run_life
    return await run_life(robot, duration_s, activity_s, exercise_motion, announce, observe_environment, program=Program())


import math
from r2b4_orchestration.person_interaction import fresh_people
from r2b4_orchestration.object_names import object_name

def choose_opportunity(life, now):
    """Prefer fresh people and unexamined knowledge; cooldowns come from memory.

    Scores describe needs, not a demonstration sequence or validation counters.
    Historical coordinates can only propose an owner-revalidated navigation skill.
    """
    memory = life.get("memory_context") or {}
    episodes = memory.get("episodes", ())
    def recent(kind, target=None, seconds=90):
        return any(e.get("type") == kind and (target is None or e.get("target") == target)
            and (0 <= now-e["time_ns"] < int(seconds*1e9) if e.get("clock_epoch") == memory.get("clock_epoch")
                 else now-life["started_ns"] < min(seconds, 30)*1e9)
            for e in episodes if type(e.get("time_ns")) is int)

    candidates = []
    def offer(score, kind, skill, parameters, purpose, speech, target=None, evidence=None, wait_s=0):
        from r2b4_orchestration.outcome_learning import life_method_weight
        if kind != "person_interaction":
            score *= life_method_weight(memory.get("learning") or {}, "life." + kind, "1")
        candidates.append((score, {"type": kind, "skill": skill, "parameters": parameters,
            "wait_s": wait_s, "purpose": purpose, "speech": speech,
            "target": target, "target_evidence": evidence}))

    env = life.get("environment") or {}
    stamp = env.get("observed_monotonic_ns")
    seeing = (env.get("state") == "OBSERVING" and type(stamp) is int and 0 <= now-stamp < 500_000_000)
    people = fresh_people(life, now)
    if people and not recent("person_interaction", seconds=75):
        person = sorted(people, key=lambda p: p["track_id"])[0]
        offer(100, "person_interaction", "follow_person",
            {"duration_s": min(25, life["activity_s"]), "target_track_id": person["track_id"]},
            "A fresh anonymous person is available; approach and follow using the existing bound tracker.",
            "Szia! Közelebb megyek hozzád, és követlek egy rövid ideig.", person["track_id"], person)
    if seeing and not people and any(e.get("type") == "person_interaction" for e in episodes) and not recent("person_search", seconds=120):
        offer(65, "person_search", "search_person", {"timeout_s": 25, "max_views": 2, "acquisition_duration_s": 3},
            "A previously encountered person is no longer visible; inspect nearby viewpoints with fresh perception.",
            "Most nem látom az előbbi embert. Körülnézek.", "anonymous_person")

    for obj in memory.get("objects", ()):
        target = obj["entity_id"]
        visible = seeing and obj.get("track_id") in env.get("fresh_object_ids", ())
        if obj.get("kind") == "live" and not visible:
            continue
        if visible and not recent("object_inspection", target, 180) and obj["distance_m"] <= 1.2:
            offer(85, "object_inspection", "observe_objects", {"timeout_s": 5},
                "Examine a nearby remembered object using a new camera/LiDAR observation.",
                "Ezt a tárgyat ismertem fel: " + object_name(obj.get("label")) + ". Közel van, megfigyelem.", target, obj)
        elif obj["distance_m"] > 1.2 and not recent("object_approach", target, 180) and not recent("object_inspection", target, 180):
            offer(70-min(obj["distance_m"], 10), "object_approach", "approach_object",
                {"entity_id": target, "timeout_s": 45, "localization_timeout_s": 3},
                "Revisit qualified last-known stationary object knowledge; navigation revalidates its map and pose.",
                ("Ezt a tárgyat ismertem fel: " + object_name(obj.get("label")) + ". Közelebb megyek hozzá."
                 if visible else "Megközelítem egy megjegyzett tárgy utolsó ismert helyét: " + object_name(obj.get("label")) + "."),
                target, obj)
    for place in memory.get("places", ()):
        if place["distance_m"] >= .75 and not recent("place_return", place["entity_id"], 150):
            offer(50-min(place["distance_m"], 10), "place_return", "go_to_place",
                {"entity_id": place["entity_id"], "timeout_s": 45, "localization_timeout_s": 3},
                "Return to a qualified remembered place with the existing semantic navigation owner.",
                "Visszatérek egy megjegyzett helyre.", place["entity_id"], place)
    return max(candidates, key=lambda row: row[0])[1] if candidates else None

def communicate_activity(activity, life, now):
    previous = life.get("communication") or {}
    communication = dict(previous)
    activity.pop("speech_context", None)
    key = activity["type"] + ":" + str(activity.get("target") or "")
    env = life.get("environment") or {}
    issue = env.get("error") if env.get("state") == "DEGRADED" else None
    memory = life.get("memory_context") or {}
    last = next((e for e in reversed(memory.get("episodes", ()))
        if e.get("clock_epoch") == memory.get("clock_epoch") and type(e.get("time_ns")) is int
        and life["started_ns"] <= e["time_ns"] <= now), {})
    outcome_key = last.get("type", "") + ":" + str(last.get("target") or "")
    results = {"exploration": "Az előző felfedező szakaszt befejeztem.",
        "place_return": "Elértem a megjegyzett helyet.",
                "object_approach": "Elértem a tárgy megközelítési pontját.",
        "object_inspection": "Új megfigyelést kaptam a vizsgált tárgyról.",
        "environment_survey": "Friss megfigyelést kaptam az elért nézőpontból.",
        "person_interaction": "Az előző követési szakaszt befejeztem.",
        "person_search": "A keresés friss személyészlelést adott."}
    result = (results.get(last.get("type")) if last.get("status") == "COMPLETED"
              and previous.get("result_key") != outcome_key else None)
    if issue and previous.get("environment_issue") != issue:
        speech = "A környezeti megfigyelés megszakadt. A helyi navigációval folytatom a feladatomat."
        communication.update(environment_issue=issue, environment_was_degraded=True)
    elif (previous.get("environment_issue") and env.get("state") == "OBSERVING"
            and type(env.get("observed_monotonic_ns")) is int
            and 0 <= now-env["observed_monotonic_ns"] < 500_000_000):
        speech = "Újra vannak friss környezeti megfigyeléseim."
        if activity["type"] in {"person_interaction", "object_approach", "object_inspection"}:
            speech += " " + activity["speech"]
        communication["environment_issue"] = None
    elif previous.get("intent_key") == key:
        speech = result
    else:
        speech = ((result + " ") if result else "") + (activity.get("speech") or "")
    if speech:
        activity["speech"] = speech
        communication.update(intent_key=key, last_request_ns=now)
        if result and result in speech:
            communication["result_key"] = outcome_key
        activity["speech_context"] = communication
    else:
        activity.pop("speech", None)
    return activity


class Program:
    name = "hyperactive_life"

    def started(self, robot, started):
        pass

    def selected(self, choice):
        pass

    def release(self):
        pass

    @staticmethod
    def ready_message(exercise_motion):
        return "A helyi érzékelési önellenőrzés kész. " + ("Ellenőrzöm a navigációt, majd felfedezek." if exercise_motion else
                "Álló helyzetben figyelem az érzékelőimet.")

    @staticmethod
    def yield_message():
        return "Új helyzetet észleltem. Módosítom a tervemet."

    async def finish(self, robot, started, finished, ready, activity, announce, speak):
        if announce:
            summary = finished["life"].get("summary") or {"completed": 0, "blocked": 0}
            await speak("Az önálló életablak véget ért. "
                f"{summary['completed']} tevékenységet fejeztem be, "
                f"{summary['blocked']} kísérlet akadályba ütközött. A mozgást leállítottam." +
                (" A környezeti megfigyelés közben nem volt folyamatos." if
                 (finished["life"].get("communication") or {}).get("environment_was_degraded") else ""))
        return finished

    @staticmethod
    def result(started, finished, ready):
        return {"status": "COMPLETED", "reason": "MEASUREMENT_WINDOW_ENDED", "goal_id": started["goal_id"],
                "goal_satisfaction": "UNASSESSED"}

    mode = "life"
    requires_origin = False

    @staticmethod
    def choose(life, now):
        return choose_opportunity(life, now) or {"type": "exploration", "skill": "room_cruise",
            "parameters": {"duration_s": life["activity_s"]}, "wait_s": 0,
            "speech": "Folytatom a környezet felfedezését.",
            "purpose": "Explore with the existing navigation and obstacle avoidance."}

    @staticmethod
    def priority(life, now):
        offer = choose_opportunity(life, now)
        return offer if offer and Program.is_priority(offer) else None
    communicate = staticmethod(communicate_activity)

    @staticmethod
    def visual_speech(life, now):
        return None

    @staticmethod
    def interruption(life, activity, now):
        priority = choose_opportunity(life, now)
        if (activity["type"] != "person_interaction" and not life.get("suspended_plan")
                and priority is not None and priority["type"] == "person_interaction"):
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
    detailed_people = False
    fresh_priority = priority

    @staticmethod
    def observe_audio(*args):
        return None

    @staticmethod
    def observe_scene(*args):
        pass

    @staticmethod
    def finish_host(*args):
        pass

    @staticmethod
    def begin_closing(*args):
        raise RuntimeError("PROGRAM_HAS_NO_CLOSING_RECIPE")

    @staticmethod
    def is_priority(objective):
        return objective.get("type") == "person_interaction"

    @staticmethod
    def suspends(reason):
        return reason == "PERSON_PRIORITY"

    @staticmethod
    def await_priority_context(life, now):
        return False

    @staticmethod
    def augment_memory(ctx, memory, now):
        pass

    @staticmethod
    def node_completed(life, activity, evidence):
        return "READY"

    @staticmethod
    def bind_action(goal, life, action, params, now):
        return params

    @staticmethod
    def remember_context(ctx, life, memory, spatial, context, status, now, enabled):
        from v3.resident_status import stop_is_acknowledged
        import hashlib
        if (not enabled or not life.get("autonomous_started_ns") or not memory["qualified"]
                or not life["exercise_motion"] or not stop_is_acknowledged(status)):
            return None
        stamp = context.get("status_time_ns")
        if (type(stamp) is not int or not 0 <= now-stamp < 500_000_000
                or any(p["distance_m"] < .75 for p in memory["places"]) or spatial.get("truncated")):
            return None
        pose = context["global_pose"]
        key = (context["persistent_map"]["map_id"], round(pose["x_m"]), round(pose["y_m"]))
        identifier = "place:life:"+hashlib.sha256(repr(key).encode()).hexdigest()[:16]
        return ctx.spatial.remember_place(entity_id=identifier, name="Önállóan megjegyzett hely", request_id=identifier)
