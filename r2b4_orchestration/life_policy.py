"""High-level autonomous activity selection and priorities.

Consumes capability-qualified offers and LVL2 recipe decisions. Owns no task
state, cursor, native-data qualification or execution lifecycle.
"""
from __future__ import annotations
import math
import hashlib
from pathlib import Path

from .skill_tasks import repository_programs
LIFE_PROGRAMS = repository_programs()
LIFE_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()

def _source_modules():
    # Each owner captures its own source when imported, even if it predates us.
    from . import brain_core, life_policy, local_task_planner, outcome_learning, object_names, life_execution, home_photos
    from .skill_tasks import recipe_sources
    from . import skill_tasks, object_observation, person_interaction, measurements, object_memory, spatial_service, person_identity, behavior_system
    from v3 import resident_status
    return (("brain", brain_core), ("policy", life_policy), ("planner", local_task_planner),
            ("learning", outcome_learning), ("object_names", object_names), ("execution", life_execution),
            ("home_photos", home_photos),
            ("skill_tasks", skill_tasks), ("objects", object_observation), ("people", person_interaction),
            ("person_identity", person_identity), ("behaviors", behavior_system), ("status", resident_status),
            ("measurements", measurements), ("object_memory", object_memory), ("spatial", spatial_service), *recipe_sources())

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
    if activity.get("task_skill") or activity["skill"] in {"continue_task", "measure_sensors"}:
        return activity
    from .skill_tasks import program_owner
    return program_owner(life["program"]).communicate(activity, life, now)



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
            return {"type": "continue_task", "skill": "continue_task"}
        from .skill_tasks import program_owner
        return program_owner(life["program"]).choose(life, now)
    return {"type": "sensor_watch", "skill": "measure_sensors",
            "parameters": {"timeout_s": 2, "after_ns": now}, "wait_s": life["activity_s"],
            "purpose": "Observe native sensor health again after the declared monitoring interval; motion is disabled."}









class LifePolicy:
    """Stateless activity and priority decisions over the closed decision input."""
    choose = staticmethod(choose_activity)

    @staticmethod
    def priority(life, now):
        from .skill_tasks import program_owner
        return program_owner(life["program"]).priority(life, now)

    @staticmethod
    def interruption(life, activity, now):
        from .skill_tasks import program_owner
        return program_owner(life["program"]).interruption(life, activity, now)

    @staticmethod
    def fresh_priority(life, now):
        from .skill_tasks import program_owner
        return program_owner(life["program"]).fresh_priority(life, now)

    @staticmethod
    def is_priority(life, objective):
        from .skill_tasks import program_owner
        return program_owner(life["program"]).is_priority(objective)

    @staticmethod
    def suspends(life, reason):
        from .skill_tasks import program_owner
        return program_owner(life["program"]).suspends(reason)

    @staticmethod
    def await_priority_context(life, now):
        from .skill_tasks import program_owner
        return program_owner(life["program"]).await_priority_context(life, now)
