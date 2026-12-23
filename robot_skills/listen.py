"""Return one Groq transcript to the skill caller without executing its text."""


async def run(robot, timeout_s=10):
    return await robot.hri.listen(timeout_s=timeout_s)
