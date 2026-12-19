"""Finite RC/FP/FACE and composed transitions; no motion by default."""
import asyncio
import time

from r2b4_orchestration.system_validation import case, report, unsupported
from robot_skills.room_cruise import _run_timed_behavior
from robot_skills.validate_perception import _progress


async def _composed(robot, plan, environment):
    phases = plan["phases"]
    if (not isinstance(phases, list) or not 2 <= len(phases) <= 4
            or any(set(p) != {"behavior", "duration_s"}
                   or p["behavior"] not in {"room_cruise", "follow_person", "face_person"} for p in phases)):
        raise ValueError("unsupported composed validation plan")
    cases = []
    async with robot.observe(ready_timeout_s=5) as observer:
        baseline = await observer.status()
        generation = baseline.get("owner_generation")
        identities = set()
        for index, phase in enumerate(phases):
            result = await _run_timed_behavior(robot, phase["behavior"], phase["duration_s"],
                                              None, None, None, None, capture=False)
            stopped_after_ns = time.monotonic_ns()
            if result.get("status") != "COMPLETED" or result.get("behavior_id") in identities:
                cases.append(case("behaviors.composed_transition", "FAIL", "PHASE_EXECUTION_NOT_PROVEN"))
                return await report(robot, "behaviors", cases, environment=environment)
            identities.add(result["behavior_id"])
            # Completion sends the owned canonical STOP. Wait for a later Core
            # observation before advancing, without revoking this invocation.
            deadline = asyncio.get_running_loop().time() + 3
            while True:
                status = await robot.read("v3.status")
                if (status.get("monotonic_ns", 0) > stopped_after_ns
                        and status.get("mission", {}).get("mode") == "STOP"
                        and status.get("safety_decision") == "STOP"
                        and status.get("enabled") is False
                        and status.get("left_output") == status.get("right_output") == 0):
                    break
                if asyncio.get_running_loop().time() >= deadline:
                    raise TimeoutError("PHASE_STOP_NOT_OBSERVED")
                await asyncio.sleep(.05)
            baseline = await observer.status()
            if baseline.get("owner_generation") != generation:
                raise ValueError("OBSERVER_RESTARTED_ACROSS_MOTION_PHASE")
            baseline = await _progress(observer, baseline, 3, after_ns=time.monotonic_ns())
            cases.append(case("behaviors.phase_" + str(index + 1), "PASS", phase["behavior"],
                              behavior_id=result["behavior_id"], mission_id=result.get("mission_id")))
    cases.append(case("behaviors.composed_transition", "PASS", "OWNED_PHASE_STOPS_AND_SURVIVING_OBSERVER"))
    cases.append(case("behaviors.target_loss_epoch", "INCONCLUSIVE", "REQUIRES_SEPARATE_FAULT_CASE"))
    return await report(robot, "behaviors", cases, environment=environment)


async def run(robot, *, environment="offline", exercise_motion=False):
    if not exercise_motion:
        return await unsupported(robot, "behaviors", "behaviors.rc_fp_face_transition", environment=environment)
    context = await robot.read("validation.context")
    if environment != "sim" or context.get("environment") != "sim":
        return await unsupported(robot, "behaviors", "behaviors.selected_plan_unavailable", environment=environment)
    plan = context["plan"]
    if plan.get("phases"):
        return await _composed(robot, plan, environment)
    name = plan["behavior"]
    if name in {"room_cruise", "follow_person", "face_person"}:
        # Virtual detections are supplied by the existing isolated Following
        # stack. This does not claim physical camera/calibration acceptance.
        result = await _run_timed_behavior(robot, name, plan["duration_s"], None, None, None, None, capture=False)
    else:
        return await unsupported(robot, "behaviors", "behaviors.selected_plan_unavailable", environment=environment)
    return await report(robot, "behaviors", [
        case("behaviors." + name, "PASS" if result.get("status") == "COMPLETED" else "FAIL",
             result.get("reason", result.get("status"))),
        case("behaviors.composed_transition", "INCONCLUSIVE", "REQUIRES_MULTI_PHASE_CASE")], environment=environment)
