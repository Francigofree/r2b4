"""One finite object visit through its own reusable SDK recipe.

entity_id selects a fresh stationary instance or a qualified last-known landmark,
including after reboot without a new detection. Success needs a new association.
Another object is never substituted. Optional audio does not gate the visit.
"""
from r2b4_orchestration.basic_skill_support import seconds


async def run(robot, entity_id: str, timeout_s: float = 90, announce: bool = True):
    seconds(timeout_s)
    from r2b4_orchestration.home_photos import HomeVisitPhotos
    photos = HomeVisitPhotos(robot, robot.invocation_id)
    try:
        result = await robot.skill.task("visit_object", {"entity_id": entity_id}, timeout_s=timeout_s,
                                        announce=announce, on_selected=photos.request)
    except RuntimeError as exc:
        if str(exc).startswith("SKILL_TASK_NOT_COMPLETED:visit_object"):
            raise RuntimeError("OBJECT_VISIT_NOT_COMPLETED:" + entity_id) from exc
        raise
    finally:
        photos.close()
    return {**result, "scope": "OBJECT_VISIT", "visits_completed": 1,
            "visits_announced": int(result["result"].get("status") == "PLAYED"), "photos": photos.snapshot()}


class Task:
    """LVL2 task semantics; Brain remains the sole graph cursor and goal owner."""

    requires_motion = True
    observe_environment = True

    @staticmethod
    def before_dispatch(activity, behavior, status):
        from r2b4_orchestration.behavior_system import BehaviorLifecycle
        from v3.resident_status import stop_is_acknowledged
        return (activity["skill"] == "approach_object" and activity.get("behavior_id") is None
                and behavior.lifecycle not in {BehaviorLifecycle.STARTING, BehaviorLifecycle.ACTIVE}
                and stop_is_acknowledged(status))

    @staticmethod
    def pending_dispatch_error(error, activity):
        return (isinstance(error, TimeoutError) and str(error) ==
                "PLACE_LOCALIZATION_TIMEOUT:" + str(activity["parameters"].get("entity_id")))

    @staticmethod
    async def execute_step(robot, activity, announce):
        if activity["skill"] == "speak":
            if not announce:
                return None
            try:
                return await robot.hri.speak(**activity["parameters"])
            except (OSError, RuntimeError, TimeoutError):
                return None
        return await robot.skill.invoke(activity["skill"], **activity["parameters"])

    @staticmethod
    def interruption_message(reason):
        return None

    @staticmethod
    def augment_memory(ctx, memory, now):
        fact = ctx.world.read(ctx.ledger_entity, "visits")
        memory["home_attempts"] = fact.to_jsonable()["value"].get("attempts", []) if fact.observation else []
        for obj in memory["objects"]:
            obj["stationary"] = ctx.objects.stationary_track(obj, now)

    @staticmethod
    def request(parameters, context, now):
        from r2b4_orchestration.object_memory import visit_candidates
        target = parameters.get("entity_id")
        if not isinstance(target, str) or not 0 < len(target) <= 256 or set(parameters) != {"entity_id"}:
            raise ValueError("visit_object requires a bounded entity_id")
        candidates = visit_candidates(context.get("memory_context") or {}, context.get("environment") or {}, now, target)
        return Task.offer(min(candidates, key=lambda row: (row["distance_m"], row["entity_id"]))) if candidates else None

    @staticmethod
    def offer(target):
        from r2b4_orchestration.object_names import object_name
        return {"type": "home_object_visit", "skill": "visit_object", "task_skill": "visit_object",
            "parameters": {"entity_id": target["navigation_target"]["entity_id"]},
            "wait_s": 0, "target": target["entity_id"], "target_evidence": target,
            "speech": ("Felkeresem egy megjegyzett tárgy utolsó ismert helyét: " if target.get("kind") == "last_known"
                       else "Felkeresem ezt a tárgyat: ") + object_name(target.get("label")) + ".",
            "purpose": "Approach a qualified instance, then prove a new observation before naming it."}

    @staticmethod
    def persist_completion(ctx, activity):
        if activity["skill"] == "speak":
            ctx.save()

    @staticmethod
    def wait_for_context(reason, elapsed_ns):
        return reason == "TARGET_CONTEXT_UNAVAILABLE" and elapsed_ns < 3_000_000_000

    @staticmethod
    def perception_target(objects, activity):
        return objects.visit_target(activity.get("target_evidence") or {}) if activity["skill"] == "inspect_object" else None

    @staticmethod
    def bind(original, node, state, context, now):
        from r2b4_orchestration.object_memory import visit_target_changed
        activity = {**original, "parameters": dict(node.parameters), "skill": node.action.removeprefix("skill.")}
        if activity["skill"] != "speak":
            reason = visit_target_changed(original["target_evidence"], context.get("memory_context") or {})
            if (reason == "TARGET_CONTEXT_UNAVAILABLE" and activity["skill"] == "approach_object"
                    and (context.get("activity") or {}).get("behavior_id")):
                # The running navigation owner already checks its bound fact
                # and localization. A partial planner view must not discard
                # that intent or establish a second motion authority.
                reason = None
            if reason:
                return None, reason
        if activity["skill"] == "inspect_object":
            from r2b4_orchestration.object_observation import observation_available
            if not observation_available(context.get("environment") or {}, now):
                return None, "OBSERVATION_CAPABILITY_UNAVAILABLE"
            activity["parameters"].update(after_ns=now, settle_s=1.2)
            activity.update(type="home_object_inspection", purpose="Reobserve the exact approached object with fresh source-bound evidence.")
        elif activity["skill"] == "speak":
            activity.update(type="home_object_named", purpose="Name the newly reobserved object and retain its visit result.")
        activity["speech"] = None
        return activity, None

    @staticmethod
    def audio(state, activity, action, parameters, result, environment, now):
        if activity["skill"] != "speak":
            return
        if action == "hri.speak" and parameters.get("text") == activity["parameters"]["text"]:
            state["audio_job"] = result.get("job_id")
            state["audio"] = dict(result)
        if (result.get("job_id") and result["job_id"] == state.get("audio_job")
                and action in {"hri.job", "hri.cancel"}):
            state["audio"] = dict(result)

    @staticmethod
    def observe(state, activity, scene, environment, objects, now, *, visit_target=None):
        if activity["skill"] != "inspect_object":
            return
        if environment.get("error"):
            state["inspection_failure"] = "OBJECT_OBSERVATION_FAILED"
        if state.get("view_in_motion") or state.get("inspection_failure"):
            return
        from r2b4_orchestration.object_observation import inspection_evidence
        view = {**activity, "selected_ns": state.get("view_after_ns", activity["selected_ns"])}
        evidence = inspection_evidence(scene, environment, objects, view, now, home=True, visit_target=visit_target)
        if evidence:
            evidence["view_after_ns"] = view["selected_ns"]
            evidence["viewpoints"] = list(state.get("inspection_views", ()))
        previous = state.get("pending_inspection") or {}
        if evidence and (evidence.get("target_observed") or previous.get("activity_id") != activity["activity_id"]
                         or not previous.get("target_observed")):
            state["pending_inspection"] = evidence

    @staticmethod
    def receipt(state, activity, action, parameters, phase, result, now):
        if activity["skill"] != "inspect_object" or action != "motion.turn_by":
            return False
        if phase == "STARTED":
            state.pop("pending_inspection", None)
            state["view_in_motion"] = True
            state["inspection_views"] = [*state.get("inspection_views", ())[-2:],
                {"turn_deg": parameters.get("angle_deg"), "started_ns": now}]
        elif state.get("view_in_motion"):
            completed = phase == "RETURNED" and isinstance(result, dict) and result.get("status") == "COMPLETED"
            state["inspection_views"][-1].update(returned_ns=now, status="COMPLETED" if completed else "UNCONFIRMED")
            if completed:
                state["view_in_motion"] = False
                state["view_after_ns"] = now
                state["viewpoints"] = state.get("viewpoints", 0)+1
            else:
                state["inspection_failure"] = "VIEWPOINT_MOTION_NOT_COMPLETED"
        return True

    @staticmethod
    def completion_input(ctx, activity):
        return {"behavior": ctx.behaviors.snapshot()} if activity["skill"] == "approach_object" else {}

    @staticmethod
    def complete(ctx, state, activity, *, announce, inputs):
        if activity["skill"] == "approach_object":
            from r2b4_orchestration.behavior_system import completed_activity_evidence
            evidence = completed_activity_evidence(inputs["behavior"], activity, home=True)
            state["approach"] = {"target": activity["target"], "plan_id": activity["plan_id"], "evidence": evidence}
        elif activity["skill"] == "inspect_object":
            evidence = state.pop("pending_inspection", None)
            if (state.get("inspection_failure") or state.get("view_in_motion") or state.get("viewpoints", 0) > 2
                    or evidence is None or evidence.get("activity_id") != activity["activity_id"]
                    or not evidence.get("target_observed")
                    or ctx.clock_ns()-evidence["observed_monotonic_ns"] >= 500_000_000):
                outcome = {"reason": state.get("inspection_failure") or
                    ("OBJECT_NOT_REOBSERVED" if evidence else "OBJECT_OBSERVATION_UNPROVEN"),
                    "inspection": evidence, "viewpoints": list(state.get("inspection_views", ()))}
                Task.remember(ctx, activity, "UNCONFIRMED", outcome)
                state.clear()
                return outcome, "BLOCKED", {}
            evidence["location"] = ctx.objects.inspection_location(activity["target_evidence"], evidence.get("matched_target"), activity["target"])
            state["inspection"] = {"target": activity["target"], "plan_id": activity["plan_id"], "evidence": evidence}
        else:
            approach, inspection = state.get("approach") or {}, state.get("inspection") or {}
            if any(row.get("target") != activity["target"] or row.get("plan_id") != activity["plan_id"] for row in (approach, inspection)):
                raise RuntimeError("HOME_VISIT_OUTCOME_UNPROVEN")
            evidence = state.get("audio") or {}
            if not announce:
                evidence = {"status": "DISABLED"}
            if evidence.get("status") not in {"PLAYED", "DISABLED", "REJECTED", "UNCONFIRMED", "FAILED", "TIMEOUT", "CANCELLED"}:
                raise RuntimeError("HOME_VISIT_AUDIO_OUTCOME_UNPROVEN")
            evidence = {**evidence, "approach": approach["evidence"], "inspection": inspection["evidence"]}
            Task.remember(ctx, activity, "COMPLETED", evidence)
            state.clear()
            return evidence, "COMPLETED", {"home_visits_completed": 1, "home_visits_announced": int(evidence["status"] == "PLAYED")}
        return evidence, "COMPLETED", {}

    @staticmethod
    def abandon(ctx, state, activity, reason, evidence, *, status="SKIPPED"):
        Task.remember(ctx, activity, status, {**evidence, "reason": reason})
        state.clear()

    @staticmethod
    def recipe(activity):
        from r2b4_orchestration.task_graph import TaskGraph, TaskNode, TaskNodeKind
        from r2b4_orchestration.object_names import object_name
        target = activity["target"]
        nodes = (
            TaskNode("act", TaskNodeKind.ACTION, action="skill.approach_object",
                parameters={"entity_id": activity["target_evidence"]["navigation_target"]["entity_id"],
                            "standoff_m": 1., "verify_arrival": True, "timeout_s": 45, "localization_timeout_s": 3},
                target_entity_id=target, timeout_s=60, on_success="inspect"),
            TaskNode("inspect", TaskNodeKind.ACTION, action="skill.inspect_object",
                parameters={"entity_id": activity["target_evidence"]["navigation_target"]["entity_id"],
                            "timeout_s": 30}, target_entity_id=target, timeout_s=32, on_success="name"),
            TaskNode("name", TaskNodeKind.ACTION, action="skill.speak",
                parameters={"text": "Ezt a tárgyat látom: " + object_name(activity["target_evidence"]["label"]) + ".",
                            "timeout_s": 30}, target_entity_id=target, timeout_s=35))
        return TaskGraph(nodes, "act", constraints=(("life_objective", activity),),
            method_id="skill.visit_object", method_version="5")

    @staticmethod
    def remember(ctx, activity, status, evidence):
        """World owns the run ledger and semantic note; Brain owns the cursor."""
        from r2b4_orchestration.object_memory import home_object_scope
        from r2b4_orchestration.world_model import ValidityScope
        target = activity.get("target_evidence") or {}
        if not target or target.get("kind") not in {"live", "last_known"}:
            return
        fact = ctx.world.read(ctx.ledger_entity, "visits")
        attempts = list(fact.to_jsonable()["value"].get("attempts", ())) if fact.observation else []
        if len(attempts) >= 16:
            raise RuntimeError("HOME_VISIT_LEDGER_FULL")
        stamp = ctx.clock_ns()
        note = {"run_id": ctx.run_id, "target": activity["target"], "label": target["label"],
                "landmark_id": target.get("landmark_id") or (target.get("navigation_target") or {}).get("entity_id"),
                "x_m": target["x_m"], "y_m": target["y_m"], "scope": home_object_scope(target),
                "status": status, "reason": evidence.get("interruption_reason") or evidence.get("reason"), "time_ns": stamp}
        if status == "COMPLETED":
            note["announcement"] = {key: evidence[key] for key in ("status", "job_id", "error") if key in evidence}
        event = ctx.world.observe(ctx.ledger_entity, "visits", {"attempts": attempts + [note]},
            domain="task_experience", measurement_time_ns=stamp, confidence=1, source="life.home")
        if not event.accepted:
            raise RuntimeError("HOME_VISIT_MEMORY_REJECTED")
        if status == "COMPLETED":
            from r2b4_orchestration.object_names import object_name
            location = evidence["inspection"]["location"]
            event = ctx.world.observe(note["landmark_id"] or activity["target"], "home_visit", dict(note,
                name_hu=object_name(target["label"]),
                **{key: location[key] for key in ("frame_id", "x_m", "y_m")},
                object_measurement_ns=location["measurement_time_ns"],
                motion_authority=False, evidence=evidence), domain="object_identity",
                measurement_time_ns=stamp, confidence=1, source="life.home",
                validity_scope=ValidityScope.from_jsonable(location["validity_scope"]))
            if not event.accepted:
                raise RuntimeError("HOME_VISIT_NOTE_REJECTED")

import hashlib as _source_hashlib
from pathlib import Path as _SourcePath
LIFE_SOURCE_HASH = _source_hashlib.sha256(_SourcePath(__file__).read_bytes()).hexdigest()
