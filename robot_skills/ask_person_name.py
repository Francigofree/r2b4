"""Bounded, target-guarded name turn; the host identity owner stores the result."""
import asyncio
import time

from r2b4_orchestration.person_interaction import (
    reference, view, at_conversation_distance, name_reply, COLORS, retained_target,
)
from r2b4_orchestration.person_identity import qualified_track_reference
from v3.resident_status import stop_is_acknowledged


async def run(robot, target_track_id, timeout_s=22):
    async with robot.objects() as objects:
        state = await objects.snapshot()
        person = await robot.read("person.state")
        target = reference(target_track_id, person, time.monotonic_ns())
        if (not stop_is_acknowledged(await robot.read("v3.status"))
                or not at_conversation_distance(view(target, person, time.monotonic_ns()))):
            raise RuntimeError("PERSON_TURN_STOP_OR_VIEW_UNPROVEN")
        color = next((o.get("clothing_color") for o in state.get("objects", ())
                      if o.get("object_id") == target_track_id), None)
        multiple = len(person.get("tracks", ())) > 1 or (person.get("processed_image") or {}).get("person_count", 0) > 1
        address = ("A "+COLORS[color]+" felsős embert kérdezem. " if multiple and color in COLORS else "Hozzád beszélek, aki előttem állsz. ")
        question = "R2B4 vagyok, egy otthoni robot. "+address+"Hogy hívnak?"
        if multiple:
            question += " Kérlek, a neved mellett mondd meg a felsőd színét is. Ha nem szeretnéd, nyugodtan mondj nemet."
        deadline = time.monotonic()+timeout_s
        for attempt in range(2):
            remaining = deadline-time.monotonic()
            if remaining < 3:
                return {"status": "TIMEOUT"}
            task = asyncio.create_task(robot.hri.ask(question, timeout_s=remaining))
            try:
                while not task.done():
                    await asyncio.wait({task}, timeout=.1)
                    await objects.snapshot()
                    current = await robot.read("person.state")
                    current_view = view(target, current, time.monotonic_ns())
                    present = (at_conversation_distance(current_view) if current_view is not None
                               else retained_target(target, current, time.monotonic_ns()) is not None)
                    if (not present
                            or not stop_is_acknowledged(await robot.read("v3.status"))):
                        return {"status": "TARGET_LOST"}
                try:
                    reply = await task
                except (OSError, RuntimeError, TimeoutError) as exc:
                    if not str(exc).startswith(("HRI_", "RuntimeError:HRI_")):
                        raise
                    return {"status": "UNAVAILABLE"}
            finally:
                if not task.done():
                    task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            if reply["status"] != "HEARD":
                return reply
            parsed = name_reply(reply.get("text", ""), multiple=multiple, clothing=color)
            if parsed["status"] in {"NAMED", "DECLINED"} or attempt:
                # Identity teaching keeps its narrower source-age contract.
                # The microphone is already off during this bounded wait.
                if parsed.get("name"):
                    until = min(deadline, time.monotonic()+.8)
                    while time.monotonic() < until:
                        current = await objects.snapshot()
                        if qualified_track_reference(target, dict(current,schema="R2B4_PERSON_STATE_V1"), now=time.monotonic_ns()):
                            break
                        await asyncio.sleep(.05)
                return {**reply, "interpretation": parsed}
            question = ("Nem értettem biztosan. Kérlek, így válaszolj: a nevem, majd a neved."
                        + (" A felsőd színét is mondd meg egy külön mondatrészben." if multiple else ""))
