"""Reach an offset in metres from the starting pose; left_m is a goal, not strafing.

Returns only after canonical finite navigation completes and stops.
"""
from r2b4_orchestration.basic_skill_support import finite_motion


async def run(robot, forward_m: float, left_m: float = 0, final_yaw_rad: float | None = None,
              timeout_s: float = 90, max_v_mps: float = .2, max_omega_rad_s: float = .6) -> dict:
    parameters = {"forward_m": forward_m, "left_m": left_m, "max_v_mps": max_v_mps,
                  "max_omega_rad_s": max_omega_rad_s}
    if final_yaw_rad is not None:
        parameters["final_yaw_rad"] = final_yaw_rad
    return await finite_motion(robot, "motion.move_relative", timeout_s, **parameters)
