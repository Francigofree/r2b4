"""Approach one fresh tracked or remembered stationary object through Nav2."""
from r2b4_orchestration.spatial_navigation import navigate


async def run(robot, entity_id=None, label=None, standoff_m=1., timeout_s=90,
              localization_timeout_s=90, max_v_mps=None, max_omega_rad_s=None, verify_arrival=False):
    if (entity_id is None) == (label is None):
        raise ValueError("supply exactly one of entity_id or label")
    if label is not None and (not isinstance(label, str) or not 0 < len(label) <= 64):
        raise ValueError("label must be a bounded nonempty string")
    known = await robot.spatial_query(entity_id=entity_id, limit=64)
    matches = [entity["entity_id"] for entity in known.get("entities", ())
               if any(fact["domain"] in {"object_landmark", "object_position"}
                      and (label is None or fact["value"].get("label") == label)
                      for fact in entity["facts"])]
    if known.get("truncated") or len(matches) > 1:
        raise ValueError("OBJECT_AMBIGUOUS:use entity_id")
    if not matches:
        raise ValueError("OBJECT_UNKNOWN")
    if matches[0].startswith("object:"):
        # Retain this invocation's observation demand during the approach.
        # A stale/replaced source never renews the behavior's bound target.
        async with robot.objects() as observations:
            return await navigate(robot, matches[0], behavior="navigate_object", observations=observations,
                standoff_m=standoff_m, verify_arrival=verify_arrival, timeout_s=timeout_s, localization_timeout_s=localization_timeout_s,
                max_v_mps=max_v_mps, max_omega_rad_s=max_omega_rad_s)
    return await navigate(robot, matches[0], behavior="navigate_object",
        standoff_m=standoff_m, verify_arrival=verify_arrival, timeout_s=timeout_s, localization_timeout_s=localization_timeout_s,
        max_v_mps=max_v_mps, max_omega_rad_s=max_omega_rad_s)
