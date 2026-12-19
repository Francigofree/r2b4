"""Observation failures and owner isolation require explicit fault injection."""
from r2b4_orchestration.system_validation import unsupported


async def run(robot, *, environment="offline"):
    return await unsupported(robot, "lifecycle", "lifecycle.blocked_observer_release", environment=environment)
