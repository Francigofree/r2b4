"""Core-free sensor freshness, source progress and own-demand release."""
from r2b4_orchestration.system_validation import measurement_check


async def run(robot, *, environment="offline"):
    return await measurement_check(robot, environment=environment)
