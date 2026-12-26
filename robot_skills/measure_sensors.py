"""Return independent native sensor/odometry observations with validity and lineage.

Unavailable or stale devices stay explicit in the result; no motion is started.
"""
import asyncio
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, timeout_s: float = 5, after_ns: int | None = None) -> dict:
    seconds(timeout_s, maximum=30)
    if after_ns is not None and (type(after_ns) is not int or after_ns < 0):
        raise ValueError("after_ns must be a nonnegative original monotonic time")
    async with robot.measurements() as measurements:
        deadline = asyncio.get_running_loop().time() + timeout_s
        while True:
            state = await measurements.snapshot()
            observed = after_ns is None or any(
                row.get("valid") is True and type(row.get("measurement_time_ns")) is int
                and row["measurement_time_ns"] >= after_ns for row in state.get("devices", ()))
            if (state.get("state") == "FAILED" or state.get("state") != "NO_DATA" and observed
                    or asyncio.get_running_loop().time() >= deadline):
                return state
            await asyncio.sleep(.1)
