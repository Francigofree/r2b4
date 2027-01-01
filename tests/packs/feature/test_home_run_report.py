"""Local HOME report through SDK/worker, live memory and archived old runs."""
import asyncio
from copy import deepcopy
from pathlib import Path
import time

import pytest

from r2b4_orchestration.world_model import WorldQuery
from tests.packs.feature.test_robot_skill_sdk import robot_service, finished
from tests.packs.feature.test_skill_runtime_lifecycle import RuntimeOwner

ROOT = Path(__file__).resolve().parents[3]


def remember(owner, run, *, complete=True, prefix="skill:run:"):
    attempts = [{"run_id": run, "target": "object:chair", "label": "chair", "status": "COMPLETED",
                 "announcement": {"status": "DISABLED"}},
                {"run_id": run, "target": "object:tv", "label": "tv", "status": "UNCONFIRMED"}]
    def observe(attribute, value):
        event = owner.world.observe(prefix+run, attribute, value, domain="task_experience",
            measurement_time_ns=time.monotonic_ns(), confidence=1, source="life.home")
        assert event.accepted
    observe("visits", {"attempts": attempts[:1]})
    observe("visits", {"attempts": attempts if complete else attempts[:1]})
    observe("summary", {"run_id": run, "phase": "WINDOW_ENDED", "attempt_count": 2,
                        "visits_completed": 1, "visits_announced": 0})
    assert owner.execute("world.save", {})["durability"] == "SAVED"
    return attempts


async def install(sdk):
    for name in ("report_home_run", "query_world", "speak"):
        await sdk.skill.create(name, (ROOT/"robot_skills"/(name+".py")).read_text())


@pytest.mark.parametrize("prefix", ["skill:run:", "home:run:"])
def test_old_run_report_survives_restart_and_ram_eviction_without_double_counting(tmp_path, prefix):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=RuntimeOwner) as (owner, backend, sdk):
            await install(sdk)
            attempts = remember(owner, "old-run", prefix=prefix)
            run = await sdk.skill.run("report_home_run", run_id="old-run", announce=False)
            first = await finished(owner, sdk, run["run_id"])
            assert first["state"] == "SUCCEEDED", first
            live = first["result"]
            assert live["source"] == "WORLD_FACTS"
            assert live["visits"] == attempts[:1] and live["incomplete"] == attempts[1:]
            # Exercise the real retention owner, not a second fake report store.
            for i in range(300):
                owner.world.observe("task:later:"+str(i), "outcome", {"number": i}, domain="task_experience",
                    measurement_time_ns=time.monotonic_ns(), confidence=1, source="test.later")
                if i%50 == 0:
                    assert owner.execute("world.save", {})["durability"] == "SAVED"
            assert not owner.world.query(WorldQuery(entity_id=prefix+"old-run")).facts
            assert owner.execute("world.save", {})["durability"] == "SAVED"
            assert not backend.calls
        async with robot_service(tmp_path, backend_factory=RuntimeOwner) as (owner, backend, sdk):
            run = await sdk.skill.run("report_home_run", run_id="old-run", announce=False)
            recalled = await finished(owner, sdk, run["run_id"])
            assert recalled["state"] == "SUCCEEDED", recalled
            report = recalled["result"]
            assert report["source"] == "MEMORY_ARCHIVE"
            for key in ("run_id", "visits", "incomplete", "text", "announcement", "visits_announced"):
                assert report[key] == live[key]
            assert not backend.calls and backend.runtime_starts == 0
    asyncio.run(scenario())


@pytest.mark.parametrize("problem", ["missing_run", "incomplete_ledger", "audio_absent", "no_visits"])
def test_report_distinguishes_missing_evidence_and_optional_audio(tmp_path, problem):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=RuntimeOwner) as (owner, backend, sdk):
            await install(sdk)
            if problem != "missing_run":
                remember(owner, "one-run", complete=problem!="incomplete_ledger")
            if problem == "no_visits":
                for attribute, value in (("visits", {"attempts": []}), ("summary",
                        {"run_id": "one-run", "phase": "WINDOW_ENDED", "attempt_count": 0,
                         "visits_completed": 0, "visits_announced": 0})):
                    owner.world.observe("skill:run:one-run", attribute, value, domain="task_experience",
                        measurement_time_ns=time.monotonic_ns(), confidence=1, source="life.home")
            run = await sdk.skill.run("report_home_run", run_id="one-run", announce=problem=="audio_absent")
            terminal = await finished(owner, sdk, run["run_id"])
            if problem in {"missing_run", "incomplete_ledger"}:
                assert terminal["state"] == "FAILED" and "HOME_REPORT_" in terminal["error"]
            else:
                assert terminal["state"] == "SUCCEEDED", terminal
                report = terminal["result"]
                if problem == "audio_absent":
                    assert report["announcement"]["status"] == "UNCONFIRMED" and len(report["visits"]) == 1
                else:
                    assert not report["visits"] and not report["incomplete"]
            assert not backend.calls and backend.runtime_starts == 0
    asyncio.run(scenario())
