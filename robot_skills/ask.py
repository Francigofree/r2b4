"""Speak a question and return one answer, without requesting robot motion."""


async def run(robot, question, timeout_s=10):
    await robot.skill.invoke("speak", text=question)
    return await robot.skill.invoke("listen", timeout_s=timeout_s)
