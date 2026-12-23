"""Submit explicit semantic observations using the existing knowledge contract.

Source, confidence, measurement time and validity scope are supplied by the
caller. This neither synthesizes fresh measurements nor grants motion rights.
"""


async def run(robot, entity_id: str, attribute: str, value, domain: str, source: str,
              measurement_time_ns: int, confidence: float = 1., **evidence) -> dict:
    return await robot.call("world.observe", entity_id=entity_id, attribute=attribute, value=value,
        domain=domain, source=source, measurement_time_ns=measurement_time_ns,
        confidence=confidence, **evidence)
