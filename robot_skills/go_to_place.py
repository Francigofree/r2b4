"""Reach a taught place through the invocation-owned navigation behavior."""
from r2b4_orchestration.spatial_navigation import navigate


async def run(robot, entity_id, timeout_s=90, localization_timeout_s=90,
              max_v_mps=None, max_omega_rad_s=None):
    return await navigate(robot, entity_id, timeout_s=timeout_s,
        localization_timeout_s=localization_timeout_s,
        max_v_mps=max_v_mps, max_omega_rad_s=max_omega_rad_s)
