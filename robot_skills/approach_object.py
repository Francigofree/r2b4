"""Approach an unambiguous remembered object, retaining live change detection."""
from r2b4_orchestration.spatial_navigation import navigate


async def run(robot, entity_id=None, label=None, standoff_m=1., timeout_s=90,
              localization_timeout_s=20, max_v_mps=None, max_omega_rad_s=None):
    if (entity_id is None) == (label is None):
        raise ValueError("supply exactly one of entity_id or label")
    if label is not None and (not isinstance(label, str) or not 0 < len(label) <= 64):
        raise ValueError("label must be a bounded nonempty string")
    known = await robot.spatial_query(entity_id=entity_id, limit=64)
    matches = [entity["entity_id"] for entity in known.get("entities", ())
               if any(fact["domain"] == "object_landmark"
                      and (label is None or fact["value"].get("label") == label)
                      for fact in entity["facts"])]
    if known.get("truncated") or len(matches) > 1:
        raise ValueError("OBJECT_AMBIGUOUS:use entity_id")
    if not matches:
        raise ValueError("OBJECT_UNKNOWN")
    async with robot.objects() as objects:
        await objects.snapshot()
        return await navigate(robot, matches[0], behavior="navigate_object", refresh=objects.snapshot,
            standoff_m=standoff_m, timeout_s=timeout_s, localization_timeout_s=localization_timeout_s,
            max_v_mps=max_v_mps, max_omega_rad_s=max_omega_rad_s)
