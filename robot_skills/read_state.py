"""Read any published robot, safety, service, memory or diagnostic resource.

The original timestamps, freshness and owner errors are preserved. Reading a
snapshot does not acquire a sensor demand or turn historical data into evidence.
"""


async def run(robot, resource: str = "robot.state", path: list | None = None):
    value = await robot.read(resource)
    if path is not None:
        if not isinstance(path, list) or len(path) > 16 or any(type(key) not in (str, int) for key in path):
            raise ValueError("path must be at most 16 object keys or list indices")
        for key in path:
            value = value[key]
    return value
