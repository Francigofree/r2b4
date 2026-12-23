"""Bounded search for any person or a taught entity using existing host behaviors.

Anonymous search scans camera viewpoints. Named search uses known locations as
hints and requires explicit identity evidence; it does not invent recognition.
"""
from r2b4_orchestration.basic_skill_support import behavior, seconds


async def run(robot, entity_id: str | None = None, timeout_s: float = 60,
              candidate_places: list | None = None, max_views: int = 4,
              acquisition_duration_s: float = 5, require_bound_track: bool = True,
              max_v_mps: float | None = None, max_omega_rad_s: float | None = None) -> dict:
    seconds(timeout_s)
    if entity_id is None and candidate_places is not None:
        raise ValueError("candidate_places requires a named entity_id")
    parameters = {"max_omega_rad_s": max_omega_rad_s}
    if entity_id is None:
        parameters.update(max_views=max_views, acquisition_duration_s=acquisition_duration_s)
    else:
        parameters.update(entity_id=entity_id, require_bound_track=require_bound_track,
                          candidate_places=candidate_places, max_v_mps=max_v_mps)
    parameters = {key: value for key, value in parameters.items() if value is not None}
    async with robot.observe(object_kind="person", ready_timeout_s=15):
        await robot.call("motion.prepare", navigation=True, following=True)
        return await behavior(robot, "search_any_person" if entity_id is None else "search_person",
                              timeout_s, **parameters)
