"""Queue a passive journal message; receipt is not durable delivery or speech."""


async def run(robot, text: str, destination: str = "journal") -> dict:
    return await robot.call("hri.report", text=text, destination=destination)
