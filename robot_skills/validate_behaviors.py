"""Finite RC/FP/FACE and composed transitions; no motion by default."""
from r2b4_orchestration.system_validation import case, report, unsupported
from robot_skills.room_cruise import _run_timed_behavior


async def run(robot, *, environment="offline", exercise_motion=False):
    if not exercise_motion:
        return await unsupported(robot, "behaviors", "behaviors.rc_fp_face_transition", environment=environment)
    context = await robot.read("validation.context")
    if environment != "sim" or context.get("environment") != "sim":
        return await unsupported(robot, "behaviors", "behaviors.selected_plan_unavailable", environment=environment)
    plan = context["plan"]
    name = plan["behavior"]
    if name in {"room_cruise", "follow_person"}:
        # Virtual detections are supplied by the existing isolated Following
        # stack. This does not claim physical camera/calibration acceptance.
        result = await _run_timed_behavior(robot, name, plan["duration_s"], None, None, None, None, capture=False)
    elif name == "face_person":
        result = await robot.call("motion.face_person", finite_timeout_s=plan["duration_s"])
    else:
        return await unsupported(robot, "behaviors", "behaviors.selected_plan_unavailable", environment=environment)
    return await report(robot, "behaviors", [
        case("behaviors." + name, "PASS" if result.get("status") == "COMPLETED" else "FAIL",
             result.get("reason", result.get("status"))),
        case("behaviors.composed_transition", "INCONCLUSIVE", "REQUIRES_MULTI_PHASE_CASE")], environment=environment)
