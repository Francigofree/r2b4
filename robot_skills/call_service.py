"""Call a published non-motion service or software tool with explicit parameters.

Use the named motion, HRI and observation skills for robot actions. This covers
installed source/config/evidence/learning tools and compute-owner lifecycle.
"""


async def run(robot, action: str, parameters: dict | None = None):
    allowed = ("source.", "docs.", "config.", "evidence.", "learning.", "subsystem.",
               "capture.", "camera.", "diag.", "replay.", "sim.", "mcap.")
    if not isinstance(action, str) or not action.startswith(allowed):
        raise ValueError("call_service requires a software tool or subsystem operation")
    if parameters is not None and not isinstance(parameters, dict):
        raise ValueError("parameters must be an object")
    if action in {"camera.photo", "camera.video"}:
        raise ValueError("use take_photo or record_video to await media completion")
    return await robot.call(action, **(parameters or {}))
