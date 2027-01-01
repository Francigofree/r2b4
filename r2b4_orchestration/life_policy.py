"""High-level autonomous activity selection and priorities.

Consumes capability-qualified offers and LVL2 recipe decisions. Owns no task
state, cursor, native-data qualification or execution lifecycle.
"""
from __future__ import annotations
import math
import hashlib
from pathlib import Path
from .object_names import object_name
from .person_interaction import fresh_people
from .object_memory import _home_attempted, home_object_scope

LIFE_PROGRAMS = frozenset({"hyperactive_life", "home_life", "visit_object", "meet_person"})
HOME_PROGRAMS = LIFE_PROGRAMS - {"hyperactive_life"}
LIFE_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()

def _source_modules():
    # Each owner captures its own source when imported, even if it predates us.
    from . import brain_core, life_policy, local_task_planner, outcome_learning, object_names, life_execution, home_photos
    from robot_skills import visit_object, meet_person
    from . import skill_tasks, object_observation, person_interaction, measurements, object_memory, spatial_service
    return (("brain", brain_core), ("policy", life_policy), ("planner", local_task_planner),
            ("learning", outcome_learning), ("object_names", object_names), ("execution", life_execution),
            ("home_photos", home_photos), ("visit_object", visit_object), ("meet_person", meet_person),
            ("skill_tasks", skill_tasks), ("objects", object_observation), ("people", person_interaction),
            ("measurements", measurements), ("object_memory", object_memory), ("spatial", spatial_service))

def policy_identity():
    return {"policy_version": "R2B4_LOCAL_LIFE_S4_V5",
            **{name + "_source_hash": module.LIFE_SOURCE_HASH for name, module in _source_modules()}}

def require_current_sources():
    """Reject a new LIFE invocation on an edited, still-loaded public owner."""
    changed = []
    for name, module in _source_modules():
        try:
            current = hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()
        except OSError:
            current = None
        if current != module.LIFE_SOURCE_HASH:
            changed.append(name)
    if changed:
        raise RuntimeError("LIFE_OWNER_SOURCE_CHANGED:" + ",".join(changed) + "; restart idle public host")

def life_parameters(exercise_motion, activity_s, observe_environment=False):
    if type(exercise_motion) is not bool or type(observe_environment) is not bool:
        raise ValueError("exercise_motion and observe_environment must be bool")
    if (type(activity_s) not in (int, float) or not math.isfinite(activity_s)
            or not .1 <= activity_s <= 120):
        raise ValueError("activity_s must be finite and in [0.1, 120]")
    return {"exercise_motion": exercise_motion, "activity_s": activity_s,
            "observe_environment": observe_environment}

def choose_activity(life, now):
    activity = _choose_activity(life, now)
    if activity["skill"] == "ask_person_name" or activity.get("type") == "home_person_close":
        return activity
    if activity["skill"] == "measure_sensors":
        return activity  # Audio must not age a completed native self-check.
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

def _choose_activity(life, now):
    """Choose from actual readiness, never from a demonstration counter."""
    if life.get("recovery_pending"):
        return {"type": "sensor_watch", "skill": "measure_sensors",
                "parameters": {"timeout_s": 2, "after_ns": now},
                "wait_s": 0 if life.get("priority_pending") else min(1., life["activity_s"]),
                "purpose": "Observe new native evidence after a stopped, blocked activity before choosing an alternative."}
    if life.get("awaiting_priority_context"):
        return {"type": "sensor_watch", "skill": "measure_sensors",
                "parameters": {"timeout_s": 2, "after_ns": now}, "wait_s": min(.1, life["activity_s"]),
                "purpose": "Await a new qualified scene before resolving the interrupted priority objective."}
    observed = life.get("sensor_evidence")
    last_sample = max((row["measurement_time_ns"] for row in observed["devices"]), default=0) if observed else 0
    if not observed or now - last_sample >= 2_000_000_000:
        return {"type": "self_check" if not observed else "sensor_watch", "skill": "measure_sensors",
                "parameters": {"timeout_s": 2, "after_ns": now},
                "wait_s": 0 if not observed or life["exercise_motion"] else life["activity_s"],
                "purpose": "Acquire new native sensor evidence before reconsidering activity."}
    if life["exercise_motion"]:
        if not life.get("navigation_readiness", {}).get("ready"):
            return {"type": "sensor_watch", "skill": "measure_sensors",
                    "parameters": {"timeout_s": 2, "after_ns": now},
                    "wait_s": min(1., life["activity_s"]),
                    "purpose": "Await qualified localization; recheck fresh owner status before requesting exploration."}
        if life.get("plan_input"):
            from .task_graph import TaskGraph
            from .life_execution import plan_activity
            pending = life["plan_input"]
            activity, reason = plan_activity(TaskGraph.from_jsonable(pending["graph"]),
                                            pending["node_id"], life, now)
            if reason is None:
                return activity
        if life.get("closing"):
            return {"type": "home_return", "skill": "return_to_origin",
                "parameters": {"timeout_s": life["return_timeout_s"]}, "wait_s": 0,
                "speech": "A munkát lezártam. Visszatérek a kezdőhelyemre és az eredeti irányomba.",
                "purpose": "Return to this invocation's qualified full starting pose."}
        if life.get("mode") == "home":
            person = choose_home_person(life, now)
            if person is not None:
                return person
            if life.get("requested_person"):
                return {"type": "sensor_watch", "skill": "measure_sensors",
                    "parameters": {"timeout_s": 2, "after_ns": now}, "wait_s": .1,
                    "purpose": "Await the requested fresh person without substituting another human."}
            opportunity = choose_home_object(life, now)
            if opportunity is not None:
                return opportunity
            if life.get("requested_target"):
                return {"type": "sensor_watch", "skill": "measure_sensors",
                    "parameters": {"timeout_s": 2, "after_ns": now}, "wait_s": .1,
                    "purpose": "Await the explicitly requested stationary object; do not substitute another target."}
            return {"type": "exploration", "skill": "room_cruise",
                    "parameters": {"duration_s": life["activity_s"]}, "wait_s": 0,
                    "speech": "Új, felkereshető tárgyat keresek.",
                    "purpose": "Find a fresh stationary object using the existing exploration owner."}
        opportunity = choose_opportunity(life, now)
        if opportunity is not None:
            return opportunity
        return {"type": "exploration", "skill": "room_cruise",
                "parameters": {"duration_s": life["activity_s"]}, "wait_s": 0,
                "speech": "Folytatom a környezet felfedezését.",
                "purpose": "Explore the available space with the existing navigation and obstacle avoidance."}
    return {"type": "sensor_watch", "skill": "measure_sensors",
            "parameters": {"timeout_s": 2, "after_ns": now}, "wait_s": life["activity_s"],
            "purpose": "Observe native sensor health again after the declared monitoring interval; motion is disabled."}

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
    return {"type": "home_person_encounter", "skill": "approach_person",
            "parameters": {"target_track_id": person["track_id"], "timeout_s": 30},
            "target": person["track_id"], "target_evidence": person, "wait_s": 0,
            "speech": "Szia! Szeretnék bemutatkozni. Lassan közelebb megyek, és egy méterre megállok.",
            "purpose": "Meet one new source-bound person before other HOME work."}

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
    memory, env = life.get("memory_context") or {}, life.get("environment") or {}
    stamp = env.get("observed_monotonic_ns")
    seeing = (env.get("state") == "OBSERVING" and type(stamp) is int and 0 <= now-stamp < 500_000_000)
    attempts = memory.get("home_attempts", ())
    if len(attempts) >= 16:
        return None  # Bounded ledger capacity cannot silently re-enable a visit.
    candidates = []
    for obj in memory.get("objects", ()):
        if (not seeing or obj.get("kind") != "live" or not obj.get("stationary")
                or obj.get("track_id") not in env.get("fresh_object_ids", ())):
            continue
        landmarks = [row for row in memory.get("object_landmarks", ())
                     if row.get("track_id") == obj["track_id"] and row.get("label") == obj.get("label")]
        if len(landmarks) != 1:
            continue
        landmark = landmarks[0]
        if _home_attempted(attempts, obj, landmark):
            continue
        if life.get("requested_target") not in (None, obj["entity_id"], landmark["entity_id"]):
            continue
        candidates.append(dict(obj, landmark_id=landmark["entity_id"], navigation_target={key: landmark.get(key)
            for key in ("entity_id", "x_m", "y_m", "validity_scope", "odometry_epoch")}))
    # Saved, localized map knowledge is useful before any new visual detection.
    # The following inspection must prove a new canonical instance association.
    if memory.get("qualified"):
        for obj in memory.get("objects", ()):
            if obj.get("kind") != "last_known":
                continue
            landmark = next((row for row in memory.get("object_landmarks", ())
                             if row["entity_id"] == obj["entity_id"]), None)
            if (landmark is None or _home_attempted(attempts, obj, landmark)
                    or any(row["landmark_id"] == obj["entity_id"] for row in candidates)
                    or life.get("requested_target") not in (None, obj["entity_id"])):
                continue
            candidates.append(dict(obj, landmark_id=landmark["entity_id"], navigation_target={key: landmark.get(key)
                for key in ("entity_id", "x_m", "y_m", "validity_scope", "odometry_epoch")}))
    if not candidates:
        return None
    obj = min(candidates, key=lambda row: (row["distance_m"], row["entity_id"]))
    return {"type": "home_object_visit", "skill": "approach_object",
        "parameters": {"entity_id": obj["navigation_target"]["entity_id"], "standoff_m": 1., "verify_arrival": True,
                       "timeout_s": 45, "localization_timeout_s": 3},
        "wait_s": 0, "target": obj["entity_id"], "target_evidence": obj,
        "speech": ("Felkeresem egy megjegyzett tárgy utolsó ismert helyét: " if obj.get("kind") == "last_known"
                   else "Felkeresem ezt a tárgyat: ") + object_name(obj.get("label")) + ".",
        "purpose": "Approach a qualified instance's last-known place, then prove a new observation before naming it."}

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
        from .outcome_learning import life_method_weight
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


class LifePolicy:
    """Stateless activity and priority decisions over the closed decision input."""
    choose = staticmethod(choose_activity)

    @staticmethod
    def priority(life, now):
        return home_person_interest(life, now) if life.get("mode") == "home" else choose_opportunity(life, now)

    @staticmethod
    def interruption(life, activity, now):
        priority = LifePolicy.priority(life, now)
        if activity["skill"] == "room_cruise" and life.get("mode") == "home":
            priority = priority or choose_home_object(life, now)
            if priority is not None:
                return ("PERSON_PRIORITY" if priority["type"] == "home_person_encounter" else "HOME_OBJECT_AVAILABLE"), priority
        if (activity["type"] not in {"person_interaction", "home_person_encounter", "home_person_name", "home_person_close"}
                and not life.get("suspended_plan") and priority is not None
                and priority["type"] in {"person_interaction", "home_person_encounter"}):
            return "PERSON_PRIORITY", priority
        return None, priority
