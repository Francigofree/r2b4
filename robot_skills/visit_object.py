"""One finite object visit through the same Brain recipe used by HOME.

entity_id selects a fresh stationary instance or a qualified last-known landmark,
including after reboot without a new detection. Success needs a new association.
Another object is never substituted. Optional audio does not gate the visit.
"""
from r2b4_orchestration.life_execution import run_life
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, entity_id: str, timeout_s: float = 90, announce: bool = True):
    seconds(timeout_s)
    return await run_life(robot, timeout_s, 1, True, announce, True, home=True, target=entity_id)
