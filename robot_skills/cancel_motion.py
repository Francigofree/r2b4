"""Cancel this invocation's current host behavior and request canonical STOP.

The enclosing skill can continue with another phase. To revoke the entire
invocation or a blocking finite primitive use robot.cancel(run_id) / robot.stop().
"""


async def run(robot, reason: str = "BASIC_CANCEL_MOTION"):
    return await robot.call("behavior.cancel", reason=reason)
