"""Speak bounded text through the shared local Piper voice owner; no motion."""


async def run(robot, text, timeout_s=30):
    return await robot.hri.speak(text, timeout_s=timeout_s)
