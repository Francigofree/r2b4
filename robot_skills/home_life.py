"""HOME H0/H1: ready start pose and owner-verified object visits.

An optional local factual report uses the World-owned visit ledger.
Introductions, person-directed report and return remain unimplemented.
The bounded work window ends with canonical STOP, without an automatic return.
"""
from r2b4_orchestration.life_execution import run_life


async def run(robot, duration_s=300, activity_s=60, announce=True):
    if duration_s is None:
        raise ValueError("home_life requires a bounded work window")
    return await run_life(robot, duration_s, activity_s, True, announce, True, home=True)
