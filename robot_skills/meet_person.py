"""One reusable Brain-owned encounter through the common HOME execution path."""
from r2b4_orchestration.life_execution import run_life


async def run(robot, target_track_id, timeout_s=90):
    return await run_life(robot, timeout_s, 30, True, True, True,
                          home=True, person_target=target_track_id)
