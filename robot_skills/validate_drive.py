"""Drive safety needs a separately selected model or authorized live case."""
from r2b4_orchestration.system_validation import unsupported


async def run(robot, *, environment="offline", exercise_motion=False):
    return await unsupported(robot, "drive", "drive.stop_cancel_owner_lease", environment=environment)
