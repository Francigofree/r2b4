"""Small result vocabulary shared by saved functional validation skills.

This module does not start a runtime, collect evidence or infer safety from a
successful Python return. Unexercised requirements remain INCONCLUSIVE.
"""
from __future__ import annotations

import asyncio
import math


def validation_timeout(value):
    if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 10:
        raise ValueError("timeout_s must be finite and within (0, 10]")
    return float(value)


def case(name, verdict, observed, **fields):
    if verdict not in {"PASS", "FAIL", "INCONCLUSIVE", "SKIPPED"}:
        raise ValueError("unknown validation verdict")
    return {"check": name, "verdict": verdict, "observed": observed, **fields}


def verdict(cases):
    required = [row for row in cases if row.get("required", True)]
    if any(row["verdict"] == "FAIL" for row in required):
        return "FAIL"
    return "PASS" if required and all(row["verdict"] == "PASS" for row in required) else "INCONCLUSIVE"


async def report(robot, component, cases, *, environment="offline"):
    if environment not in {"offline", "sim", "live"}:
        raise ValueError("environment must be offline, sim or live")
    invocation = getattr(robot, "invocation_id", None)
    binding = {"invocation_id": invocation, "source_hash": None, "config_id": None}
    if invocation:
        state = await robot.skill.status(invocation)
        binding["source_hash"] = state.get("source_hash")
    try:
        context = await robot.read("validation.context")
    except (AttributeError, RuntimeError, KeyError):
        context = {}
    binding.update(production_source=context.get("source_id"), config_id=context.get("config_id"),
                   artifact=context.get("artifact"))
    for row in cases:
        binding["config_id"] = binding["config_id"] or row.get("config_id")
    return {"schema": "R2B4_SYSTEM_VALIDATION_V1", "component": component,
            "environment": environment, "verdict": verdict(cases), "binding": binding,
            "cases": cases,
            "safety": "INCONCLUSIVE", "capture_integrity": "INCONCLUSIVE", "replay": "INCONCLUSIVE"}


async def unsupported(robot, component, requirement, *, environment="offline"):
    return await report(robot, component, [case(requirement, "INCONCLUSIVE", "NOT_EXERCISED")],
                        environment=environment)


async def measurement_check(robot, *, pose=False, environment="offline", timeout_s=5):
    """Use only the independent public measurement session, never Core status."""
    name = "localization" if pose else "sensors"
    cases = []
    try:
        catalog = await robot.capabilities()
        descriptor = catalog.get("capabilities", {}).get("measurements.open", {})
        if descriptor.get("environment") != environment:
            return await unsupported(robot, name, name + ".selected_environment_unavailable", environment=environment)
        async with robot.measurements() as observer:
            deadline = asyncio.get_running_loop().time() + timeout_s
            first = await observer.snapshot()
            while (not first.get("devices") or any(row["state"] != "FRESH" for row in first["devices"])):
                if asyncio.get_running_loop().time() >= deadline:
                    break
                await asyncio.sleep(.1)
                first = await observer.snapshot()
            await asyncio.sleep(.1)
            second = await observer.snapshot()
            rows = second.get("devices", [])
            selected = [row for row in rows if row.get("kind") == "local_odometry"] if pose else rows
            ready = bool(selected) and all(row.get("state") == "FRESH" for row in selected)
            cases.append(case(name + ".fresh", "PASS" if ready else "INCONCLUSIVE",
                "FRESH" if ready else "NO_FRESH_MEASUREMENT", config_id=second.get("config_id")))
            identities = {(row["device_id"], row["kind"]): row for row in first.get("devices", [])}
            progressed = any((old := identities.get((row["device_id"], row["kind"]))) is not None
                and row.get("sequence", -1) > old.get("sequence", -1)
                and row.get("measurement_time_ns", 0) > old.get("measurement_time_ns", 0)
                for row in selected)
            cases.append(case(name + ".source_progress", "PASS" if progressed else "INCONCLUSIVE",
                              "NEW_SOURCE_MEASUREMENT" if progressed else "NO_NEW_MEASUREMENT"))
            if first.get("generation") != second.get("generation"):
                cases.append(case(name + ".continuity", "FAIL", "PRODUCER_RESTARTED"))
            else:
                cases.append(case(name + ".continuity", "PASS", "SAME_PRODUCER_GENERATION"))
        cases.append(case(name + ".own_release", "PASS", "SESSION_CLOSED"))
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        cases.append(case(name + ".observation", "INCONCLUSIVE", f"{type(exc).__name__}:{exc}"[:180]))
    # Readiness is distinct from injected loss/identity/consumer-isolation tests.
    cases.append(case(name + ".loss_identity_isolation", "INCONCLUSIVE", "REQUIRES_INTEGRATION_CASE"))
    return await report(robot, name, cases, environment=environment)
