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


# Only repository-declared recipes run host-side. Listing user skill files still
# parses AST without importing them; ordinary user skills execute in workers.
from pathlib import Path
from functools import lru_cache
import importlib.util
import hashlib
from types import SimpleNamespace

RECIPE_ROOT = Path(__file__).resolve().parents[1] / "robot_skills"


@lru_cache(maxsize=32)
def _recipe(name, root, kind="task_recipe"):
    from .skill_library import SkillLibrary
    library = SkillLibrary(root)
    if library._basic.get(name, {}).get(kind) is not True:
        raise ValueError("SKILL_RECIPE_NOT_DECLARED:" + name)
    source = library.load(name)
    if not source.descriptor["availability"].get("ready"):
        raise ValueError("SKILL_RECIPE_UNAVAILABLE:" + name)
    spec = importlib.util.spec_from_file_location("r2b4_recipe_"+name, source.path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    owner = module.Task if kind == "task_recipe" else module.Program
    owner.source_hash = source.source_hash
    loaded = SimpleNamespace(__file__=str(source.path), LIFE_SOURCE_HASH=source.source_hash)
    return owner, loaded


def recipe_owner(name):
    if not isinstance(name, str) or not name.isidentifier() or len(name) > 128:
        raise ValueError("SKILL_RECIPE_NAME_INVALID")
    return _recipe(name, str(RECIPE_ROOT))[0]


def program_owner(name):
    return _recipe(name, str(RECIPE_ROOT), "autonomy_program")[0]


def repository_programs():
    from .skill_library import SkillLibrary
    return frozenset(name for name, metadata in SkillLibrary(RECIPE_ROOT)._basic.items()
                     if metadata.get("autonomy_program") is True)


def recipe_sources():
    from .skill_library import SkillLibrary
    library = SkillLibrary(RECIPE_ROOT)
    return tuple(("recipe:"+name+":"+kind, _recipe(name, str(RECIPE_ROOT), kind)[1])
                 for name, metadata in library._basic.items() for kind in ("task_recipe", "autonomy_program")
                 if metadata.get(kind) is True)


def task_owner(objective):
    name = objective.get("task_skill")
    return recipe_owner(name) if name is not None else None


def task_state(life, activity=None):
    task = life.get("skill_task") or {}
    if activity is not None and (not task or task.get("owner") != "skill."+activity.get("task_skill", "")
            or task.get("plan_id") != activity.get("plan_id")):
        raise RuntimeError("SKILL_TASK_BINDING_MISMATCH")
    return task.get("state", {})


import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
