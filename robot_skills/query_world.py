"""Query semantic knowledge; old memories are knowledge, never motion permission."""


async def run(robot, entity_id: str | None = None, attribute: str | None = None,
              domain: str | None = None, require_current: bool = False, limit: int = 32,
              kind: str = "facts", scope: dict | None = None, after_sequence: int = 0,
              since_utc: str | None = None, until_utc: str | None = None) -> dict:
    return await robot.query(entity_id=entity_id, attribute=attribute, domain=domain,
        require_current=require_current, limit=limit, kind=kind, scope=scope, after_sequence=after_sequence,
        since_utc=since_utc, until_utc=until_utc)
