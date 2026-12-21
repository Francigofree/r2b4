"""Speak one short greeting using the installed voice output, while stationary."""
import time


async def run(robot):
    state = await robot.read("v3.status")
    stamp = state.get("monotonic_ns")
    if (type(stamp) is not int or not 0 <= time.monotonic_ns() - stamp < 500_000_000
            or (state.get("mission") or {}).get("mode") != "STOP"
            or state.get("safety_decision") != "STOP" or state.get("fault_layer")
            or state.get("enabled") is not False
            or state.get("left_output") != 0 or state.get("right_output") != 0):
        raise RuntimeError("GREETING_REQUIRES_FRESH_STOP")
    # Deliberately executed in the supervised skillworker, never the host or
    # motor loop. Existing TTS and playback have their own bounded deadlines.
    # Global STOP kills the worker's process group, including its audio player.
    from r2b4_orchestration.executor import speak_text
    text = "Szia! Én R2B4 vagyok. Folytatom a bejárást."
    speak_text(text, project_root=robot.root)
    return {"status": "PLAYED", "delivery": "audio", "text": text}
