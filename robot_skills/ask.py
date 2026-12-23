"""Speak a question and return one answer, without requesting robot motion."""


async def run(robot, question, timeout_s=30):
    return await robot.hri.ask(question, timeout_s=timeout_s)
