"""One standalone SDK encounter on the existing Brain goal and cursor."""


async def run(robot, target_track_id, timeout_s=90):
    return await robot.skill.task("meet_person", {"target_track_id": target_track_id}, timeout_s=timeout_s)


class Task:
    """LVL2 task semantics; Brain remains the sole graph cursor and goal owner."""

    requires_motion = True
    observe_environment = True

    @staticmethod
    def before_dispatch(activity, behavior, status):
        return False

    @staticmethod
    def pending_dispatch_error(error, activity):
        return False

    @staticmethod
    async def execute_step(robot, activity, announce):
        if activity["skill"] == "speak":
            try:
                return await robot.hri.speak(**activity["parameters"])
            except (OSError, RuntimeError, TimeoutError):
                return None
        try:
            return await robot.skill.invoke(activity["skill"], **activity["parameters"])
        except (OSError, RuntimeError, TimeoutError) as exc:
            if activity["skill"] != "ask_person_name" or not str(exc).startswith(("HRI_", "RuntimeError:HRI_")):
                raise
            return {"status": "UNAVAILABLE"}

    @staticmethod
    def interruption_message(reason):
        return ("Most elvesztettelek szem elől. Folytatom a feladatomat." if reason == "YIELD" else
                "Most nem tudlak biztonságosan megszólítani. Folytatom a feladatomat.")

    @staticmethod
    def augment_memory(ctx, memory, now):
        fact = ctx.world.read(ctx.ledger_entity, "encounters")
        memory["home_encounters"] = fact.to_jsonable()["value"].get("attempts", []) if fact.observation else []

    @staticmethod
    def request(parameters, context, now):
        from r2b4_orchestration.person_interaction import fresh_people
        target = parameters.get("target_track_id")
        if not isinstance(target, str) or not target.startswith("person-") or len(target) > 256 or set(parameters) != {"target_track_id"}:
            raise ValueError("meet_person requires a current target_track_id")
        person = next((p for p in fresh_people(context, now) if p["track_id"] == target), None)
        return Task.offer(person) if person else None

    @staticmethod
    def offer(person):
        return {"type": "home_person_encounter", "skill": "meet_person", "task_skill": "meet_person",
            "parameters": {"target_track_id": person["track_id"]}, "target": person["track_id"],
            "target_evidence": person, "wait_s": 0,
            "purpose": "Meet one source-bound person, with explicit name attribution and durable encounter memory."}

    @staticmethod
    def persist_completion(ctx, activity):
        if activity["skill"] in {"approach_person", "ask_person_name"}:
            ctx.save()

    @staticmethod
    def wait_for_context(reason, elapsed_ns):
        return reason == "PERSON_TARGET_LOST" and elapsed_ns < 2_000_000_000

    @staticmethod
    def perception_target(objects, activity):
        return None

    @staticmethod
    def bind(original, node, state, context, now):
        from r2b4_orchestration.person_interaction import fresh_people, same_person_source
        activity = {**original, "parameters": dict(node.parameters), "skill": node.action.removeprefix("skill.")}
        if activity["skill"] == "speak":
            note = state.get("encounter") or {}
            activity.update(type="home_person_close", parameters={"timeout_s": 12, "text":
                ("Örülök, hogy megismertelek, "+note["name"]+". Folytatom a feladatomat." if note.get("name") else
                 "Rendben, nem baj, ha most nem beszélgetünk. Folytatom a feladatomat.")})
            activity.pop("speech", None)
            return activity, None
        current = next((p for p in fresh_people(context, now) if p["track_id"] == node.target_entity_id), None)
        if current is None or not same_person_source(current, original["target_evidence"]):
            return None, "PERSON_TARGET_LOST"
        activity["target_evidence"] = current
        if activity["skill"] == "approach_person":
            activity["speech"] = "Szia! Szeretnék bemutatkozni. Lassan közelebb megyek, és egy méterre megállok."
        if activity["skill"] == "ask_person_name":
            activity.update(type="home_person_name")
            activity.pop("speech", None)
        return activity, None

    @staticmethod
    def audio(state, activity, action, parameters, result, environment, now):
        if activity["skill"] == "ask_person_name":
            turn = dict(state.get("turn") or {})
            if action == "hri.ask" and result.get("job_id"):
                turn = {"job_id": result["job_id"], "status": result.get("status"),
                    "multiple_people": len(environment.get("people", ())) > 1 or environment.get("person_count", 0) > 1,
                    "clothing": activity["target_evidence"].get("clothing_color"),
                    "continuous": turn.get("continuous", True), "started_ns": now}
            if result.get("job_id") == turn.get("job_id") and action in {"hri.job", "hri.cancel"}:
                turn.update(result)
            state["turn"] = turn
        elif activity["type"] == "home_person_close":
            if action == "hri.speak" and parameters.get("text") == activity["parameters"]["text"]:
                state["close_audio"] = dict(result)
            elif result.get("job_id") and result["job_id"] == (state.get("close_audio") or {}).get("job_id"):
                state["close_audio"] = dict(result)

    @staticmethod
    def observe(state, activity, scene, environment, objects, now, *, visit_target=None):
        if activity["skill"] != "ask_person_name" or not state.get("turn"):
            return
        from r2b4_orchestration.person_interaction import conversation_present
        turn = dict(state["turn"])
        ref = {**activity["target_evidence"], "target_track_id": activity["target"]}
        if not conversation_present(ref, dict(scene, schema="R2B4_PERSON_STATE_V1"), now):
            turn["continuous"] = False
        if len(environment["people"]) > 1 or environment["person_count"] > 1:
            turn["multiple_people"] = True
        state["turn"] = turn

    @staticmethod
    def completion_input(ctx, activity):
        if activity["skill"] == "approach_person":
            return {"behavior": ctx.behaviors.snapshot(), "status": ctx.robot.read("v3.status")}
        if activity["skill"] == "ask_person_name":
            return {"person": ctx.robot.read("person.state"), "status": ctx.robot.read("v3.status")}
        return {}

    @staticmethod
    def complete(ctx, state, activity, *, announce, inputs):
        if activity["skill"] == "approach_person":
            from r2b4_orchestration.behavior_system import completed_activity_evidence
            evidence = completed_activity_evidence(inputs["behavior"], activity, status=inputs["status"])
            state.clear()
            Task.remember(ctx, activity, {"status": "APPROACHED", **evidence})
        elif activity["skill"] == "ask_person_name":
            from r2b4_orchestration.person_interaction import completed_turn_outcome
            turn = state.pop("turn", {})
            ref = {**activity["target_evidence"], "target_track_id": activity["target"]}
            current, status = inputs["person"], inputs["status"]
            outcome = completed_turn_outcome(ref, current, status, turn, ctx.clock_ns())
            evidence = ctx.people.remember_encounter(target=ref, person_state=current, run_id=ctx.run_id, outcome=outcome, audio=turn)
            state["encounter"] = evidence
            Task.remember(ctx, activity, evidence)
            return evidence, "COMPLETED", {"person_encounter": evidence}
        else:
            evidence = {"encounter": state.get("encounter"),
                        "closing": state.pop("close_audio", {"status": "UNCONFIRMED"})}
        return evidence, "COMPLETED", {}

    @staticmethod
    def abandon(ctx, state, activity, reason, evidence, *, status="SKIPPED"):
        Task.remember(ctx, activity, {"status": reason, **evidence})
        state.clear()

    @staticmethod
    def recipe(activity):
        from r2b4_orchestration.task_graph import TaskGraph, TaskNode, TaskNodeKind
        target = activity["target"]
        nodes = (
            TaskNode("approach", TaskNodeKind.ACTION, action="skill.approach_person",
                parameters={"target_track_id": target, "timeout_s": 30}, target_entity_id=target, timeout_s=35, on_success="name"),
            TaskNode("name", TaskNodeKind.ACTION, action="skill.ask_person_name",
                parameters={"target_track_id": target, "timeout_s": 30}, target_entity_id=target,
                timeout_s=35, on_success="close"),
            TaskNode("close", TaskNodeKind.ACTION, action="skill.speak",
                parameters={"text": "Köszönöm. Folytatom a feladatomat.", "timeout_s": 12},
                target_entity_id=target, timeout_s=15))
        return TaskGraph(nodes, "approach", constraints=(("life_objective", activity),),
                         method_id="skill.meet_person", method_version="1")

    @staticmethod
    def remember(ctx, activity, evidence):
        fact = ctx.world.read(ctx.ledger_entity, "encounters")
        rows = list(fact.to_jsonable()["value"].get("attempts", ())) if fact.observation else []
        rows = [r for r in rows if r["target_track_id"] != activity["target"]]
        note = {"target_track_id": activity["target"], "time_ns": ctx.clock_ns(),
                "clothing_color": activity["target_evidence"].get("clothing_color"), **evidence}
        event = ctx.world.observe(ctx.ledger_entity, "encounters", {"attempts": [*rows, note][-16:]},
            domain="task_experience", measurement_time_ns=ctx.clock_ns(), confidence=1., source="life.home")
        if not event.accepted:
            raise RuntimeError("HOME_ENCOUNTER_MEMORY_REJECTED")

import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
