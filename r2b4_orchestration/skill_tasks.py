"""LVL2 recipe dispatch and capability access; no goal, cursor or lifecycle.

Task state is a JSON value stored on the existing Brain goal. Only its recipe
owner interprets it. The caller supplies capability owners, never the policy
or the executive itself.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class TaskCapabilities:
    robot: object
    behaviors: object
    world: object
    objects: object
    people: object
    spatial: object
    persist: object
    clock_ns: object
    run_id: str
    goal_id: str

    def save(self):
        self.spatial.sync_world()
        if not self.persist(force=True):
            raise RuntimeError("HOME_VISIT_MEMORY_NOT_DURABLE")


def task_owner(objective):
    # Explicit, bounded catalog: these are the same modules invoked standalone.
    from robot_skills.visit_object import VisitObject
    from robot_skills.meet_person import MeetPerson
    return {"home_object_visit": VisitObject, "home_object_inspection": VisitObject,
            "home_object_named": VisitObject, "home_person_encounter": MeetPerson,
            "home_person_name": MeetPerson, "home_person_close": MeetPerson}.get(objective.get("type"))


def task_state(life):
    return (life.get("skill_task") or {}).get("state", {})


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
