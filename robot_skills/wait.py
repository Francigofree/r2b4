"""Yield for a bounded duration without retaining or granting a motion right."""
import asyncio
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, duration_s: float = 1) -> dict:
    seconds(duration_s, "duration_s", zero=True)
    await asyncio.sleep(duration_s)
    return {"status": "COMPLETED", "duration_s": duration_s}
