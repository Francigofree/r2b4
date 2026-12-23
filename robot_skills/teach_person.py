"""Persist a human-supplied name for an explicitly selected fresh person track.

This teaches a runtime binding, not autonomous face recognition after reboot.
"""


async def run(robot, name: str, target_track_id: str, request_id: str,
              entity_id: str | None = None, aliases: list | None = None) -> dict:
    parameters = {"name": name, "target_track_id": target_track_id, "request_id": request_id}
    if entity_id is not None:
        parameters["entity_id"] = entity_id
    if aliases is not None:
        parameters["aliases"] = aliases
    async with robot.objects() as objects:
        await objects.snapshot()
        async with robot.observe(object_kind="person", ready_timeout_s=15) as observer:
            await observer.person_state()
            return await robot.call("person.teach", **parameters)
