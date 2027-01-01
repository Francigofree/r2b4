"""Save one calibrated JPEG through the shared vision owner, without overwriting."""


async def run(robot, output: str, stream: str = "lores", timeout_s: float = 15) -> dict:
    return await robot.call("camera.photo", output=output, stream=stream, timeout_s=timeout_s)
