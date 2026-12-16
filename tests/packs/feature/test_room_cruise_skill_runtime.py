"""Saved RC source across SDK/socket/worker, duration evidence and owner cleanup."""
import asyncio
from pathlib import Path

import pytest

from test_robot_skill_sdk import eventually, finished, robot_service
from test_skill_runtime_lifecycle import RuntimeOwner


class CruiseOwner(RuntimeOwner):
    reads = RuntimeOwner.reads | {"motion.session"}
    actions = RuntimeOwner.actions | {"motion.prepare"}
    capability_names = frozenset(reads | actions)

    def read(self, resource):
        if resource == "motion.session":
            return {"running": self.runtime_pid is not None, "recording": {"mode": "full", "hz": 50}}
        return super().read(resource)

    def execute(self, action, **parameters):
        parameters.pop("navigation", None)
        return super().execute("operator.runtime.start" if action == "motion.prepare" else action, **parameters)


@pytest.mark.parametrize("preexisting", [False, True])
@pytest.mark.parametrize("fail_admission", [False, True])
def test_saved_cruise_uses_proven_behavior_and_releases_only_its_runtime(tmp_path, preexisting, fail_admission):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=CruiseOwner) as (owner, backend, sdk):
            if preexisting:
                backend.runtime_pid = 9001
            backend.fail_after_start = fail_admission
            source = (Path(__file__).resolve().parents[3] / "robot_skills/room_cruise.py").read_text()
            saved = await sdk.skill.create("room_cruise", source)
            # This compatibility API is also the public legacy explore route.
            started = await sdk.call("behavior.room_cruise", max_duration_s=.1, capture=False)
            assert started["name"] == "room_cruise" and started["source_hash"] == saved["source_hash"]
            deadline = asyncio.get_running_loop().time() + 6
            while owner.skills.active:
                assert asyncio.get_running_loop().time() < deadline
                await asyncio.to_thread(owner.poll_safely)
                await asyncio.sleep(.02)
            terminal = await finished(owner, sdk, started["run_id"])
            assert not terminal.get("callback_error"), terminal
            assert terminal["state"] == ("FAILED" if fail_admission else "SUCCEEDED"), terminal
            if not fail_admission:
                result = terminal["result"]
                assert result["status"] == "COMPLETED" and result["execution_started_ns"] > 0
                assert result["measurement_time_ns"] >= result["execution_started_ns"]
                action, parameters = backend.calls[0]
                assert action == "v3.command.explore" and parameters["capture"] is False
                if preexisting:
                    assert parameters["capture_mode"] == "full" and parameters["capture_hz"] == 50
            assert not backend.active
            assert backend.runtime_stops == (0 if preexisting else 1)
            assert backend.runtime_pid == (9001 if preexisting else None)
    asyncio.run(scenario())


def test_cli_interrupt_revokes_its_own_run_without_shutting_down_an_operator(monkeypatch, tmp_path):
    from v3 import interface_cli
    calls = []

    class Interface:
        def execute(self, action, **parameters):
            calls.append((action, parameters))
            return {"run_id": "own", "state": "RUNNING"}

    monkeypatch.setattr(interface_cli, "RobotInterface", lambda **kw: Interface())
    monkeypatch.setattr(interface_cli.time, "sleep", lambda seconds: (_ for _ in ()).throw(KeyboardInterrupt()))
    assert interface_cli.main(["rc", "60"], project_root=tmp_path) == 130
    assert calls[-1] == ("skill.stop", {"run_id": "own", "reason": "CLI_EXIT"})
    assert [action for action, _ in calls] == ["skill.run", "skill.status", "skill.stop"]
