"""Save or select the existing SLAM Toolbox graph, using its native workflow.

save needs mapping mode; select/new require stopped mapping consumers and affect
the next start. A selected initial pose is a hint, never a localization result.
"""


async def run(robot, operation: str = "status", name: str | None = None,
              initial_pose: list | None = None, mode: str = "localization") -> dict:
    if operation not in {"status", "save", "select", "new"}:
        raise ValueError("map operation must be status, save, select or new")
    if operation != "select" and (initial_pose is not None or mode != "localization"):
        raise ValueError("initial_pose and mode apply only to select")
    if operation in {"status", "new"} and name is not None:
        raise ValueError("name applies only to save/select")
    if operation == "select":
        return await robot.maps.select(name, initial_pose=initial_pose, mode=mode)
    if operation == "save":
        return await robot.maps.save(name)
    return await getattr(robot.maps, operation)()
