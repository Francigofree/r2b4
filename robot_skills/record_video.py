"""Save a bounded calibrated H264/MP4 clip through the shared media owner."""
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, output: str, duration_s: float = 5, bitrate: int = 4_000_000,
              fps: float = 5) -> dict:
    seconds(duration_s, "duration_s", 120)
    if type(bitrate) is not int or not 1 <= bitrate <= 20_000_000:
        raise ValueError("bitrate must be an integer in 1..20000000")
    return await robot.call("camera.video", output=output, duration_s=duration_s, bitrate=bitrate, fps=fps)
