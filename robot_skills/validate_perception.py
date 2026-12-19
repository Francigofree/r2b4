"""Readiness alone does not prove frame lineage and independent consumer release."""
from r2b4_orchestration.system_validation import unsupported


async def run(robot, *, environment="offline"):
    return await unsupported(robot, "perception", "perception.frame_generation_release", environment=environment)
