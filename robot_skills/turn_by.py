"""Turn by degrees (-180..180, positive left), completing with canonical STOP."""
from r2b4_orchestration.basic_skill_support import finite_motion


async def run(robot, angle_deg: float, timeout_s: float = 30, max_omega_rad_s: float = .6) -> dict:
    return await finite_motion(robot, "motion.turn_by", timeout_s,
                               angle_deg=angle_deg, max_omega_rad_s=max_omega_rad_s)
