"""Functional acceptance coordinator; missing required evidence is INCONCLUSIVE.

All subskills share this invocation through the existing SDK invoke operation.
Default execution requests observations only and starts no motion behavior.
"""
import asyncio

from r2b4_orchestration.system_validation import case, report, verdict


COMPONENTS = ("sensors", "drive", "localization", "navigation", "perception", "lifecycle", "behaviors")


async def run(robot, *, environment="offline", components=None, exercise_motion=False):
    selected = COMPONENTS if components is None else components
    if (not isinstance(selected, (list, tuple)) or not selected or len(selected) > len(COMPONENTS)
            or len(set(selected)) != len(selected) or any(name not in COMPONENTS for name in selected)):
        raise ValueError("components must be distinct supported component names")
    cases = []
    results = []
    for name in selected:
        try:
            parameters = {"environment": environment}
            if name in {"drive", "navigation", "behaviors"}:
                parameters["exercise_motion"] = exercise_motion
            result = await robot.skill.invoke("validate_" + name, **parameters)
            if result.get("schema") != "R2B4_SYSTEM_VALIDATION_V1" or result.get("component") != name:
                raise ValueError("invalid component result")
            result["verdict"] = verdict(result["cases"])
            results.append(result)
            cases.append(case(name, result["verdict"], "COMPONENT_RESULT"))
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            cases.append(case(name, "INCONCLUSIVE", f"{type(exc).__name__}:{exc}"[:180]))
    for name in COMPONENTS:
        if name not in selected:
            cases.append(case(name, "INCONCLUSIVE", "REQUIRED_COMPONENT_NOT_SELECTED"))
    result = await report(robot, "system", cases, environment=environment)
    result["components"] = results
    return result
