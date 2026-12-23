"""Query known places, objects and map-qualified spatial context without moving."""


async def run(robot, entity_id: str | None = None, require_current: bool = False,
              limit: int = 32, kind: str = "entities") -> dict:
    return await robot.spatial_query(entity_id=entity_id, require_current=require_current,
                                     limit=limit, kind=kind)
