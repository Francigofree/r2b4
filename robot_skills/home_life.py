"""HOME: owner-verified object visits, factual report and bounded return.

An optional local factual report uses the World-owned visit ledger.
Fresh person encounters take precedence over object work. Person-directed
closing reports remain a separate roadmap slice.
Normal work-window expiry admits return; STOP/failure never does.
"""
from r2b4_orchestration.life_execution import run_life


async def run(robot, duration_s=300, activity_s=60, announce=True, return_to_start=True, return_timeout_s=90):
    if duration_s is None:
        raise ValueError("home_life requires a bounded work window")
    return await run_life(robot, duration_s, activity_s, True, announce, True, home=True,
                          return_to_start=return_to_start, return_timeout_s=return_timeout_s)
