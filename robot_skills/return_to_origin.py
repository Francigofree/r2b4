"""Return to the active Brain invocation's origin, verifying full-pose arrival.

Requires an origin captured by HOME or a finite Brain objective. The host
resolves it; the worker cannot submit coordinates or revive a past invocation.
"""
from r2b4_orchestration.basic_skill_support import behavior, seconds


async def run(robot, timeout_s: float = 90):
    seconds(timeout_s, maximum=180)
    await robot.call("motion.prepare", navigation=True)
    return await behavior(robot, "return_to_origin", timeout_s)
