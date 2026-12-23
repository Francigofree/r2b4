"""Persist current public world/spatial memory; does not save SLAM geometry."""


async def run(robot) -> dict:
    result = await robot.call("world.save")
    if result.get("durability") != "SAVED":
        raise RuntimeError("WORLD_MEMORY_NOT_DURABLE")
    return result
