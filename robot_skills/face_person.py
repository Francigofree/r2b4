"""Face a current person for a finite interval, with the canonical Following owner."""
from robot_skills.room_cruise import _run_timed_behavior, _validate_duration


async def run(robot, duration_s: float = 5, max_omega_rad_s: float | None = None) -> dict:
    _validate_duration(duration_s)
    async with robot.observe(object_kind="person", ready_timeout_s=15):
        return await _run_timed_behavior(robot, "face_person", duration_s, None,
                                         max_omega_rad_s, None, None, capture=False)
