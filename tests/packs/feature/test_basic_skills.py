"""LVL0 discovery, editable copies and real SDK/worker composition without hardware."""
import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import shutil
import time

import pytest

from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from r2b4_orchestration.skill_library import SkillLibrary
from test_robot_skill_sdk import FakeCanonicalOwner, finished, robot_service


ROOT = Path(__file__).resolve().parents[3]


def install_library(project):
    shutil.copytree(ROOT / "robot_skills", project / "robot_skills", ignore=shutil.ignore_patterns("__pycache__"))
    return SkillLibrary(project / "robot_skills")


def test_basic_catalog_is_readable_protected_and_copy_is_editable(tmp_path):
    library = install_library(tmp_path)
    before = library.load("speak")
    assert before.descriptor["level"] == 0 and before.descriptor["read_only"] is True
    assert before.descriptor["parameters"]["text"]["required"] is True
    assert before.descriptor["parameters"]["timeout_s"]["default_value"] == 30
    for method in (library.create, library.update):
        with pytest.raises(PermissionError, match="BASIC_SKILL_READ_ONLY"):
            method("speak", "async def run(robot): return 'changed'")
    with pytest.raises(PermissionError):
        library.copy("wait", "speak")
    assert library.load("speak").source_hash == before.source_hash
    copied = library.copy("speak", "my_speech")
    assert copied["read_only"] is False and copied["origin"] == "user" and copied["level"] is None
    assert copied["source_hash"] == before.source_hash
    library.update("my_speech", "async def run(robot, text='custom'): return text")
    assert library.load("speak").source_hash == before.source_hash
    with pytest.raises(FileExistsError):
        library.copy("speak", "my_speech")
    # Missing protected files must not become writable runtime replacements.
    (library.root / "speak.py").unlink()
    missing = next(row for row in library.list() if row["name"] == "speak")
    assert missing["read_only"] and missing["level"] == 0 and not missing["availability"]["ready"]
    with pytest.raises(PermissionError):
        library.create("speak", before.source)


class SemanticOwner(FakeCanonicalOwner):
    actions = FakeCanonicalOwner.actions | {"motion.prepare", "motion.turn_by", "motion.move_relative", "motion.navigate"}
    capability_names = frozenset(FakeCanonicalOwner.reads | actions)

    def execute(self, action, **parameters):
        if action == "motion.prepare":
            return {"running": True, "recording": {"mode": "full", "hz": 50}}
        result = super().execute(action, **parameters)
        if result.get("status") == "COMPLETED":
            self.active = False  # Finite provider completion includes STOP.
        return result


def test_sdk_discovery_copy_and_nested_basic_sequence_cross_real_worker(tmp_path):
    install_library(tmp_path)

    async def scenario():
        async with robot_service(tmp_path, backend_factory=SemanticOwner) as (owner, backend, sdk):
            basic = await sdk.skill.list(level=0)
            assert basic and all(row["read_only"] for row in basic)
            assert {row["category"] for row in basic} == {"system", "motion", "perception", "memory", "hri", "media"}
            assert all(row["availability"]["ready"] for row in basic)
            assert await sdk.skill.list("speak", level=0, category="hri")
            assert not await sdk.skill.list("speak", level=0, category="motion")
            procedures = await sdk.skill.list(level=1)
            assert {"approach_object", "go_to_place", "return_to_origin"} <= {r["name"] for r in procedures}
            tasks = await sdk.skill.list(level=2)
            visit = next(r for r in tasks if r["name"] == "visit_object")
            assert {"approach_object", "inspect_object", "speak"} <= set(visit["uses"])
            inspection = await sdk.skill.describe("inspect_object")
            assert inspection["level"] == 1 and inspection["requires_motion"]
            assert {"observe_objects", "query_spatial", "turn_by"} <= set(inspection["uses"])
            assert "report_home_run" not in visit["uses"]
            life = await sdk.skill.list(level=3)
            assert any(row["name"] == "hyperactive_life" and row["origin"] == "repository" for row in life)
            assert all(row["level"] == 3 for row in life)
            description = await sdk.skill.describe("turn_by")
            assert description["requires_motion"] and description["parameters"]["angle_deg"]["required"]
            source = await sdk.skill.source("turn_by")
            assert source["descriptor"] == description
            advertised = (await sdk.capabilities())["capabilities"]["skill.turn_by"]
            assert advertised["level"] == 0 and advertised["read_only"]
            for operation in ("create", "update"):
                with pytest.raises(RuntimeError, match="BASIC_SKILL_READ_ONLY"):
                    await getattr(sdk.skill, operation)("turn_by", "async def run(robot): return 1")
            copied = await sdk.skill.copy("wait", "my_wait")
            assert not copied["read_only"]
            await sdk.skill.update("my_wait", "async def run(robot): return 'editable'")
            run = await sdk.skill.run("read_state", resource="test.sensor")
            terminal = await finished(owner, sdk, run["run_id"])
            assert terminal["state"] == "SUCCEEDED" and terminal["result"]["lineage"]["producer"] == "fake-device"
            assert not backend.calls
            event = await sdk.skill.invoke("observe_world", entity_id="preference:test", attribute="greeting",
                value="Szia", domain="user_preference", source="HUMAN", measurement_time_ns=time.monotonic_ns())
            assert event["accepted"] is True
            knowledge = await sdk.skill.invoke("query_world", entity_id="preference:test")
            assert knowledge["facts"][0]["value"] == "Szia"
            assert (await sdk.skill.invoke("save_memory"))["durability"] == "SAVED"
            assert (await sdk.skill.invoke("query_spatial"))["entities"] == []
            await sdk.skill.create("composed_basics", '''async def run(robot):
    sample = await robot.skill.invoke("read_state", resource="test.sensor")
    results = await robot.skill.sequence([
        {"name": "wait", "parameters": {"duration_s": 0}},
        {"name": "turn_by", "parameters": {"angle_deg": sample["value"], "timeout_s": 2}},
        {"name": "move_relative", "parameters": {"forward_m": .1, "timeout_s": 2}}])
    return {"sample": sample, "results": results}
''')
            run = await sdk.skill.run("composed_basics")
            terminal = await finished(owner, sdk, run["run_id"])
            assert terminal["state"] == "SUCCEEDED", terminal
            assert [row["status"] for row in terminal["result"]["results"]] == ["COMPLETED"] * 3
            assert [action for action, _ in backend.calls] == ["motion.turn_by", "motion.move_relative"]
            assert backend.calls[0][1]["angle_deg"] == terminal["result"]["sample"]["value"]
            assert all(params["session_owner_pid"] > 0 for _, params in backend.calls)
            assert not owner.skills.active and not backend.active
    asyncio.run(scenario())


def test_sequence_failure_or_cancellation_does_not_start_later_step():
    async def scenario():
        robot = AsyncRobotSDK()
        called = []
        async def fail(name, **parameters):
            called.append(name)
            return {"status": "FAILED", "reason": "source lost"}
        robot.skill.invoke = fail
        steps = [{"name": "first"}, {"name": "second"}]
        with pytest.raises(RuntimeError, match="SKILL_STEP_FAILED:first"):
            await robot.skill.sequence(steps)
        assert called == ["first"]
        # Validate all step shapes before the first can have an effect.
        called.clear()
        with pytest.raises(ValueError):
            await robot.skill.sequence([steps[0], {"name": "second", "parameters": []}])
        assert not called
        entered = asyncio.Event()
        async def wait(name, **parameters):
            called.append(name)
            entered.set()
            await asyncio.Event().wait()
        robot.skill.invoke = wait
        task = asyncio.create_task(robot.skill.sequence(steps))
        await entered.wait()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert called == ["first"]
    asyncio.run(scenario())


@pytest.mark.parametrize("outcome", ["success", "error", "cancel"])
def test_person_basic_releases_only_its_observer_on_every_exit(outcome):
    from robot_skills import observe_person
    async def scenario():
        opened, closed = [], []
        sample = {"tracks": [], "measurement_time_ns": 123, "vision_generation": "camera-1"}
        entered = asyncio.Event()
        class Robot:
            @asynccontextmanager
            async def objects(self):
                try:
                    yield self
                finally:
                    closed.append("objects")
            async def snapshot(self):
                return {"vision_generation": "camera-1"}
            @asynccontextmanager
            async def observe(self, **parameters):
                opened.append(parameters)
                try:
                    yield self
                finally:
                    closed.append("own")
            async def person_state(self):
                entered.set()
                if outcome == "error":
                    raise RuntimeError("detector failed")
                if outcome == "cancel":
                    await asyncio.Event().wait()
                return sample
        robot = Robot()
        if outcome == "success":
            assert await observe_person.run(robot) is sample
        elif outcome == "error":
            with pytest.raises(RuntimeError, match="detector failed"):
                await observe_person.run(robot)
        else:
            task = asyncio.create_task(observe_person.run(robot))
            await entered.wait()
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
        assert len(opened) == 1 and closed == ["own", "objects"]
    asyncio.run(scenario())


def test_bounded_discovery_can_return_all_capabilities_in_worker_sized_pages():
    from robot_skills import get_capabilities
    rows = {"action." + str(i): {"kind": "action", "description": "x" * 8000,
            "parameters": {"value": {"required": True}}, "ready": False} for i in range(90)}
    class Robot:
        async def capabilities(self):
            return {"capabilities": rows}
    async def scenario():
        found, offset = {}, 0
        while offset is not None:
            page = await get_capabilities.run(Robot(), offset=offset)
            assert len(json.dumps(page).encode()) < 32_000
            assert not found.keys() & page["capabilities"].keys()
            found.update(page["capabilities"])
            offset = page["next_offset"]
        assert found.keys() == rows.keys() and all(not row["ready"] for row in found.values())
    asyncio.run(scenario())


def test_sdk_media_stays_outside_host_action_lock_and_receives_cancellation(monkeypatch, tmp_path):
    from r2b4_perception import camera_media
    import threading
    entered, cancelled = threading.Event(), threading.Event()
    def capture(output, duration_s, *, root, cancel_event):
        assert root == tmp_path
        entered.set()
        assert cancel_event.wait(2)
        cancelled.set()
        raise RuntimeError("cancelled")
    monkeypatch.setattr(camera_media, "capture_h264_video", capture)
    async def scenario():
        robot = AsyncRobotSDK(root=tmp_path)
        task = asyncio.create_task(robot.call("camera.video", output="unused.mp4", duration_s=20))
        assert await asyncio.to_thread(entered.wait, 1)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert await asyncio.to_thread(cancelled.wait, 1)
    asyncio.run(scenario())


def test_map_basic_uses_existing_owner_and_preserves_selection_refusal(monkeypatch, tmp_path):
    from tools import slam_toolbox
    from robot_skills import manage_map
    calls = []
    def save(root, name):
        calls.append((root, name))
        return {"state": "SAVED", "map_id": "same-graph", "map_revision": "graph-1"}
    def select(root, name, pose, mode):
        raise RuntimeError("stop SLAM and its V3/Nav2 consumers before changing the map")
    monkeypatch.setattr(slam_toolbox, "save", save)
    monkeypatch.setattr(slam_toolbox, "select_map", select)
    async def scenario():
        robot = AsyncRobotSDK(root=tmp_path)
        assert (await manage_map.run(robot, "save", name="room"))["map_id"] == "same-graph"
        with pytest.raises(RuntimeError, match="stop SLAM"):
            await manage_map.run(robot, "select", name="room")
        with pytest.raises(ValueError):
            await manage_map.run(robot, "save", initial_pose=[0, 0, 0])
        assert calls == [(tmp_path, "room")]
    asyncio.run(scenario())


def test_basic_composition_preserves_recorded_source_and_canonical_replay(tmp_path):
    from r2b4_orchestration.skill_simulation import MotorlessSkillSimulator
    from v3.replay import replay_capture
    library = install_library(tmp_path)
    library.create("basic_observation", '''async def run(robot):
    sample = await robot.skill.invoke("read_state", resource="simulation.observation")
    await robot.skill.invoke("report", text=sample["label"])
    return {"observed": sample}
''')
    sample = {"label": "person-present", "measurement_time_ns": 17, "sequence": 4,
              "lineage": {"message_id": "original-source-4"}}
    scenario = {"kind": "semantic_trace", "resources": {"simulation.observation": [sample]},
                "expected_result": {"observed": sample}, "expected_reports": [sample["label"]]}
    with MotorlessSkillSimulator(ROOT, library) as simulator:
        trial = simulator.trial("basic_observation", {}, scenario, timeout_s=5)
    assert trial["runtime"]["state"] == "SUCCEEDED", trial["runtime"]
    assert trial["assessment"]["status"] == "PASSED", trial["assessment"]
    assert trial["physical_output"] is False
    assert trial["runtime"]["result"] == {"observed": sample}
    assert trial["observations"] == [{"resource": "simulation.observation", "sample": sample}]
    replay = replay_capture(trial["capture"], project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]


def test_finite_basic_cancellation_revokes_admitted_primitive_instead_of_only_closing_socket():
    from robot_skills import move_relative
    async def scenario():
        entered = asyncio.Event()
        stopped = []
        class Robot:
            async def call(self, action, **parameters):
                if action == "motion.prepare":
                    return {}
                entered.set()
                await asyncio.Event().wait()
            async def stop(self):
                stopped.append(True)
        task = asyncio.create_task(move_relative.run(Robot(), forward_m=.4))
        await entered.wait()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert stopped == [True]
    asyncio.run(scenario())
