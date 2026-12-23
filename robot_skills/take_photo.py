"""Save one calibrated JPEG through the shared vision owner, without overwriting."""


async def run(robot, output: str, stream: str = "lores") -> dict:
    return await robot.call("camera.photo", output=output, stream=stream)
