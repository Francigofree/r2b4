"""Navigation acceptance requires a reachable goal and a selected test environment."""
from r2b4_orchestration.system_validation import case, report, unsupported


async def run(robot, *, environment="offline", exercise_motion=False):
    if not exercise_motion:
        return await unsupported(robot, "navigation", "navigation.goal", environment=environment)
    context = await robot.read("validation.context")
    # This first motion adapter is explicitly simulation-only. An environment
    # parameter can never authorize physical motion or select a live fallback.
    if environment != "sim" or context.get("environment") != "sim" or context["plan"]["behavior"] != "navigate":
        return await unsupported(robot, "navigation", "navigation.selected_plan_unavailable", environment=environment)
    plan = context["plan"]
    result = await robot.call("motion.navigate", **plan["goal"], finite_timeout_s=plan["duration_s"])
    cases = [case("navigation.reachable_goal", "PASS" if result.get("status") == "COMPLETED" else "FAIL",
                  result.get("reason", result.get("status")), command_id=result.get("command_id")),
             case("navigation.loss_resume_cancel", "INCONCLUSIVE", "REQUIRES_SEPARATE_FAULT_CASE")]
    return await report(robot, "navigation", cases, environment=environment)
