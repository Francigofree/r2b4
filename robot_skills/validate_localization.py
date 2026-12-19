"""Observe original local odometry without starting a Motion Core."""
from r2b4_orchestration.system_validation import measurement_check


async def run(robot, *, environment="offline"):
    return await measurement_check(robot, pose=True, environment=environment)
