"""Continuous local life through the shared SDK/Brain lifecycle."""
from r2b4_orchestration.life_execution import run_life


async def run(robot, duration_s=None, activity_s=20, exercise_motion=True, announce=True, observe_environment=True):
    return await run_life(robot, duration_s, activity_s, exercise_motion, announce, observe_environment)
