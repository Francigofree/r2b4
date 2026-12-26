"""Small local activity policy; Brain owns decisions and the worker's lifecycle.

No evaluator thresholds, motion authority, sensor owner or scheduler lives here.
The first slice uses native health observation and the existing RoomCruise skill.
"""
from __future__ import annotations

import math
import hashlib
from pathlib import Path
from collections.abc import Mapping


def policy_identity():
    return {"policy_version": "R2B4_LOCAL_LIFE_S1_V1",
            "policy_source_hash": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}


def life_parameters(exercise_motion, activity_s, observe_environment=False):
    if type(exercise_motion) is not bool or type(observe_environment) is not bool:
        raise ValueError("exercise_motion and observe_environment must be bool")
    if (type(activity_s) not in (int, float) or not math.isfinite(activity_s)
            or not .1 <= activity_s <= 120):
        raise ValueError("activity_s must be finite and in [0.1, 120]")
    return {"exercise_motion": exercise_motion, "activity_s": activity_s,
            "observe_environment": observe_environment}


def require_ready(status, now):
    stamp = status.get("monotonic_ns") if isinstance(status, Mapping) else None
    if type(stamp) is not int or not 0 <= now - stamp < 500_000_000:
        raise RuntimeError("LIFE_STATUS_STALE")
    if status.get("state") != "RUNNING" or status.get("fault_layer"):
        raise RuntimeError("LIFE_RUNTIME_FAULT")
    decision, reason = status.get("safety_decision"), status.get("safety_reason")
    if decision != "ALLOW" and not (decision == "STOP" and reason == "NOT_ACTIVE"):
        raise RuntimeError("LIFE_SAFETY_STOP:" + str(reason))
    generation = ((status.get("estimate") or {}).get("localization_quality") or {}).get("generation")
    return {"monotonic_ns": stamp, "safety_decision": decision, "safety_reason": reason,
            "generation": generation}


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
    """Choose from actual readiness, never from a demonstration counter."""
    if life.get("recovery_pending"):
        return {"type": "sensor_watch", "skill": "measure_sensors",
                "parameters": {"timeout_s": 2, "after_ns": now},
                "wait_s": min(1., life["activity_s"]),
                "purpose": "Observe new native evidence after a stopped, blocked exploration before choosing again."}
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
        return {"type": "exploration", "skill": "room_cruise",
                "parameters": {"duration_s": life["activity_s"]}, "wait_s": 0,
                "purpose": "Explore the available space with the existing navigation and obstacle avoidance."}
    return {"type": "sensor_watch", "skill": "measure_sensors",
            "parameters": {"timeout_s": 2, "after_ns": now}, "wait_s": life["activity_s"],
            "purpose": "Observe native sensor health again after the declared monitoring interval; motion is disabled."}
