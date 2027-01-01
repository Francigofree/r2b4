"""One source-bound 1 m viewpoint, facing and fresh canonical STOP proof."""
import asyncio
import time

from r2b4_orchestration.basic_skill_support import seconds
from r2b4_orchestration.person_interaction import reference, view, at_conversation_distance
from v3.resident_status import stop_is_acknowledged


async def run(robot, target_track_id, timeout_s=30):
    seconds(timeout_s, maximum=60)
    async with robot.objects() as objects:
        await objects.snapshot()
        await robot.call("motion.prepare", navigation=True)
        # Cold navigation preparation must not age the admitted person view.
        try:
            async with asyncio.timeout(2):
                while True:
                    snapshot = await objects.snapshot()
                    try:
                        reference(target_track_id, dict(snapshot, schema="R2B4_PERSON_STATE_V1"), time.monotonic_ns())
                        break
                    except ValueError:
                        await asyncio.sleep(.05)
        except TimeoutError:
            pass  # The behavior owner records target loss and canonical STOP.
        state = await robot.call("behavior.start", name="approach_person", target_track_id=target_track_id,
            max_duration_s=timeout_s, session_watchdog_s=timeout_s+3, max_v_mps=.15)
        identity = state["behavior_id"]
        deadline = time.monotonic()+timeout_s+3
        try:
            while state["lifecycle"] in {"STARTING", "ACTIVE"}:
                if time.monotonic() >= deadline:
                    raise TimeoutError("PERSON_APPROACH_TIMEOUT")
                await asyncio.sleep(.1)
                await objects.snapshot()
                state = await robot.read("behavior.state")
                if state["behavior_id"] != identity:
                    raise RuntimeError("PERSON_APPROACH_REPLACED")
            if state["lifecycle"] != "COMPLETED" or not state.get("result", {}).get("arrival_verified"):
                raise RuntimeError("PERSON_APPROACH_FAILED:"+str(state.get("reason")))
            target = state["result"]
            async with asyncio.timeout(3):
                while True:
                    status = await robot.read("v3.status")
                    current = view(target, await robot.read("person.state"), time.monotonic_ns())
                    if (stop_is_acknowledged(status) and status["monotonic_ns"] >= state["measurement_time_ns"]
                            and at_conversation_distance(current)
                            and current["person_measurement_ns"] >= state["measurement_time_ns"]):
                        return {"status": "COMPLETED", "behavior_id": identity, "target": target,
                                "stop_time_ns": status["monotonic_ns"], **current}
                    await objects.snapshot()
                    await asyncio.sleep(.05)
        finally:
            if state.get("behavior_id") == identity and state["lifecycle"] in {"STARTING", "ACTIVE"}:
                await robot.call("behavior.cancel", reason="PERSON_APPROACH_SKILL_EXIT")
