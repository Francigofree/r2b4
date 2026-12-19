"""Acceptance must never turn a missing check or Python success into PASS."""
import asyncio
from types import SimpleNamespace

from robot_skills import system_validation
from r2b4_orchestration.system_validation import verdict


def test_missing_required_case_and_skip_are_not_pass():
    assert verdict([]) == "INCONCLUSIVE"
    assert verdict([{"verdict": "SKIPPED"}]) == "INCONCLUSIVE"
    assert verdict([{"verdict": "PASS"}, {"verdict": "INCONCLUSIVE"}]) == "INCONCLUSIVE"
    assert verdict([{"verdict": "FAIL"}, {"verdict": "INCONCLUSIVE"}]) == "FAIL"


def test_coordinator_recomputes_verdict_and_keeps_unselected_requirements():
    async def invoke(name, **parameters):
        return {"schema": "R2B4_SYSTEM_VALIDATION_V1", "component": name.removeprefix("validate_"),
                "verdict": "PASS", "cases": [{"verdict": "INCONCLUSIVE"}]}
    robot = SimpleNamespace(invocation_id=None, skill=SimpleNamespace(invoke=invoke))
    result = asyncio.run(system_validation.run(robot, components=["sensors"]))
    assert result["verdict"] == "INCONCLUSIVE"
    assert len(result["cases"]) == len(system_validation.COMPONENTS)
    assert result["components"][0]["verdict"] == "INCONCLUSIVE"
    assert result["safety"] == result["capture_integrity"] == result["replay"] == "INCONCLUSIVE"
