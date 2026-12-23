"""Requalify an explicit named-person target against the current identity owner.

Uses current tracker/runtime/vision identity, not a remembered name as motion
evidence. The returned target can be passed to a task's next decision.
"""


async def run(robot, target: dict) -> dict:
    return await robot.call("person.validate_target", target=target)
