"""Reach a pose in the current localization frame, awaiting completion and STOP.

For durable map targets use go_to_place; local coordinates expire with runtime.
"""
from r2b4_orchestration.basic_skill_support import finite_motion


async def run(robot, x_m: float, y_m: float, yaw_rad: float | None = None,
              frame_id: str = "R2B4_BOOT_ROBOT_MAP", timeout_s: float = 90,
              max_v_mps: float = .2, max_omega_rad_s: float = .6) -> dict:
    parameters = {"x_m": x_m, "y_m": y_m, "frame_id": frame_id,
                  "max_v_mps": max_v_mps, "max_omega_rad_s": max_omega_rad_s}
    if yaw_rad is not None:
        parameters["yaw_rad"] = yaw_rad
    return await finite_motion(robot, "motion.navigate", timeout_s,
                               wait_for_completion=True, **parameters)
