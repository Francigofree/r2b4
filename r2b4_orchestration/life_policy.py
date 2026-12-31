"""Small local activity policy; Brain owns decisions and the worker's lifecycle.

No evaluator thresholds, motion authority, sensor owner or scheduler lives here.
SpatialService qualifies remembered targets; perception retains native source time.
"""
from __future__ import annotations

import math
import hashlib
from pathlib import Path
from collections.abc import Mapping

from .object_names import object_name

LIFE_PROGRAMS = frozenset({"hyperactive_life", "home_life", "visit_object"})
HOME_PROGRAMS = LIFE_PROGRAMS - {"hyperactive_life"}

LIFE_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def _source_modules():
    # Each owner captures its own source when imported, even if it predates us.
    from . import brain_core, life_policy, local_task_planner, outcome_learning, object_names, life_execution
    return (("brain", brain_core), ("policy", life_policy), ("planner", local_task_planner),
            ("learning", outcome_learning), ("object_names", object_names), ("execution", life_execution))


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


def measurement_evidence(snapshot, now, after_ns):
    """Keep original native provenance; a fresh envelope cannot renew old data."""
    if (not isinstance(snapshot, Mapping) or snapshot.get("schema") != "R2B4_MEASUREMENTS_V1"
            or snapshot.get("state") != "AVAILABLE" or not snapshot.get("generation")
            or not snapshot.get("config_id")):
        raise RuntimeError("LIFE_SENSOR_EVIDENCE_UNAVAILABLE")
    rows = []
    for row in snapshot.get("devices", ()):
        if not isinstance(row, Mapping):
            continue
        stamp = row.get("measurement_time_ns") if isinstance(row, Mapping) else None
        if (row.get("valid") is True and row.get("state") == "FRESH"
                and type(stamp) is int and after_ns <= stamp <= now
                and now - stamp < 500_000_000 and type(row.get("sequence")) is int):
            rows.append({key: row.get(key) for key in (
                "device_id", "kind", "sequence", "measurement_time_ns", "generation")})
    if not rows:
        raise RuntimeError("LIFE_SENSOR_DATA_STALE_OR_INVALID")
    return {"generation": snapshot["generation"], "config_id": snapshot["config_id"],
            "devices": rows[:32]}


def choose_activity(life, now):
    activity = _choose_activity(life, now)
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


def spatial_opportunities(spatial, context, now):
    """Close a small decision input from the spatial owner's qualified view."""
    result = {"places": [], "objects": [], "object_landmarks": [],
              "revision": spatial.get("revision"), "qualified": False}
    if not spatial.get("truncated"):
        for entity in spatial.get("entities", ()):
            for fact in entity.get("facts", ()):
                value = fact.get("value") or {}
                if (fact.get("domain") == "object_landmark" and fact.get("source") == "object_memory"
                        and fact.get("freshness") == "FRESH" and fact.get("state") in {"KNOWN", "LIKELY"}
                        and not fact.get("conflicts") and value.get("state") == "STATIONARY"):
                    result["object_landmarks"].append(dict(value, entity_id=entity["entity_id"],
                        clock_epoch=fact.get("clock_epoch"),
                        validity_scope=fact.get("validity_scope"), measurement_time_ns=fact.get("measurement_time_ns")))
    context = context or {}
    persistent, pose = context.get("persistent_map") or {}, context.get("global_pose") or {}
    stamp = context.get("status_time_ns")
    local = context.get("local_pose") or {}
    if (not spatial.get("truncated") and type(stamp) is int and 0 <= now-stamp < 500_000_000
            and context.get("local_geometry_usable") is True and local.get("frame_id") == "R2B4_ODOM_LOCAL"
            and all(type(local.get(k)) in (int, float) and math.isfinite(local[k]) for k in ("x_m", "y_m"))):
        for entity in spatial.get("entities", ()):
            for fact in entity.get("facts", ()):
                value = fact.get("value") or {}
                point = value.get("tracking_position_odom_m")
                if (fact.get("domain") != "object_position" or fact.get("freshness") != "FRESH"
                        or fact.get("state") not in {"KNOWN", "LIKELY"} or fact.get("conflicts") or value.get("label") == "person"
                        or not value.get("tracker_generation") or not value.get("vision_generation")
                        or (value.get("odometry_epoch") or {}).get("odom_generation") != context.get("localization_generation")
                        or not isinstance(point, (list, tuple)) or len(point) != 2
                        or any(type(v) not in (int, float) or not math.isfinite(v) for v in point)
                        or type(value.get("expires_ns")) is not int or now >= value["expires_ns"]):
                    continue
                result["objects"].append(dict(entity_id=entity["entity_id"], kind="live", label=value.get("label"),
                    track_id=value.get("track_id"), tracker_generation=value["tracker_generation"],
                    vision_generation=value["vision_generation"], odometry_epoch=value["odometry_epoch"],
                    world_revision=fact.get("world_revision"), measurement_time_ns=fact.get("measurement_time_ns"),
                    x_m=point[0], y_m=point[1], distance_m=math.hypot(point[0]-local["x_m"], point[1]-local["y_m"]),
                    map_id=None, map_revision=None))
    if (spatial.get("truncated") or persistent.get("localized") is not True
            or persistent.get("mode") != "localization" or type(stamp) is not int
            or not 0 <= now-stamp < 500_000_000
            or any(type(pose.get(k)) not in (int, float) or not math.isfinite(pose[k]) for k in ("x_m", "y_m"))):
        return result
    result["qualified"] = True
    for entity in spatial.get("entities", ()):
        for fact in entity.get("facts", ()):
            scope, value = fact.get("validity_scope") or {}, fact.get("value") or {}
            if (fact.get("freshness") != "FRESH" or fact.get("state") != "KNOWN" or fact.get("conflicts")
                    or scope.get("map_id") != persistent.get("map_id")
                    or scope.get("map_revision") != persistent.get("map_revision")
                    or scope.get("frame_id") != "R2B4_BOOT_ROBOT_MAP"
                    or any(type(value.get(k)) not in (int, float) or not math.isfinite(value[k]) for k in ("x_m", "y_m"))):
                continue
            domain = fact.get("domain")
            if domain == "room_topology" and fact.get("source") in {"place_teaching:HUMAN", "place_memory:AUTONOMOUS"}:
                bucket = "places"
            elif domain == "object_landmark" and fact.get("source") == "object_memory" and value.get("state") == "STATIONARY":
                if any(obj.get("track_id") == value.get("track_id") for obj in result["objects"]):
                    continue
                bucket = "objects"
            else:
                continue
            result[bucket].append({"entity_id": entity["entity_id"], "label": value.get("label"),
                "kind": "last_known" if domain == "object_landmark" else "place",
                "track_id": value.get("track_id"), "world_revision": fact.get("world_revision"),
                "measurement_time_ns": fact.get("measurement_time_ns"),
                "x_m": value["x_m"], "y_m": value["y_m"],
                "distance_m": math.hypot(value["x_m"]-pose["x_m"], value["y_m"]-pose["y_m"]),
                "map_id": scope["map_id"], "map_revision": scope["map_revision"]})
    return result


def fresh_people(life, now):
    env = life.get("environment") or {}
    stamp = env.get("observed_monotonic_ns")
    if (env.get("state") != "OBSERVING" or type(stamp) is not int
            or not 0 <= now-stamp < 500_000_000):
        return []
    return [p for p in env.get("people", ()) if type(p.get("measurement_time_ns")) is int
            and 0 <= now-p["measurement_time_ns"] < 350_000_000
            and now < p.get("expires_ns", 0)]


def visual_objects(snapshot, now):
    """Original tracker image evidence, independent of physical range knowledge."""
    tracker, vision = (snapshot.get(key) for key in ("tracker_generation", "vision_generation"))
    if any(not isinstance(value, str) or not 0 < len(value) <= 64 for value in (tracker, vision)):
        return []
    result = []
    for obj in snapshot.get("objects", ())[:16]:
        stamp, label, identifier = (obj.get(key) for key in ("image_measurement_ns", "label", "object_id"))
        confidence = obj.get("confidence")
        if (type(stamp) is not int or not 0 <= now-stamp < 500_000_000
                or not isinstance(label, str) or not 0 < len(label) <= 64 or label == "person"
                or not isinstance(identifier, str) or not identifier.endswith(":"+tracker)
                or type(confidence) not in (int, float) or not .45 <= confidence <= 1):
            continue
        result.append(dict(track_id=identifier, label=label, image_measurement_ns=stamp,
            confidence=confidence, tracker_generation=tracker, vision_generation=vision,
            range_known=(obj.get("range_status") == "FRESH"
                         and type(obj.get("range_scan_ns")) is int
                         and 0 <= now-obj["range_scan_ns"] < 500_000_000
                         and type(obj.get("range_valid_until_ns")) is int
                         and now < obj["range_valid_until_ns"])))
    return result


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


def _home_attempted(attempts, obj, landmark):
    return any(old.get("landmark_id") == landmark["entity_id"] or old.get("target") in
        {obj["entity_id"], landmark["entity_id"]} or
        (not old.get("landmark_id") and old.get("label") == obj.get("label")
         and old.get("scope") == home_object_scope(obj)
         and math.hypot(old["x_m"]-obj["x_m"], old["y_m"]-obj["y_m"]) <= .5) for old in attempts)


def home_object_scope(obj):
    import json
    return json.dumps(obj.get("odometry_epoch"), sort_keys=True, separators=(",", ":"))


def plan_activity(graph, node_id, life, now):
    """Rebind an objective's next node to current knowledge, never old motor rights."""
    node = graph.node(node_id)
    original = graph.to_jsonable()["constraints"]["life_objective"]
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
