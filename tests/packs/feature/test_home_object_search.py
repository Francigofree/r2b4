"""Bounded object search through the production HOME SDK/worker/task path."""
import asyncio
import json
import threading
import time

import pytest

from tests.packs.feature.test_home_life import HomeBackend, HomeScene, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_skill_audio import audio_stack


def turns(backend):
    return [p for action, p in backend.calls if action == "motion.turn_by"]


@pytest.mark.parametrize("found_view", [0, 1, 2, None])
def test_home_search_reuses_visit_and_only_names_a_reobserved_landmark(tmp_path, found_view):
    played = []
    def play(text, *, cancel_event):
        played.append(text)
        return "test-player"

    async def scenario():
        with audio_stack(tmp_path, play=play):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                class SearchScene(HomeScene):
                    def snapshot(self):
                        state = super().snapshot()
                        activity = ((owner.brain.snapshot()["primary_goal"] or {}).get("life") or {}).get("activity") or {}
                        if activity.get("skill") == "inspect_object":
                            if found_view is None or len(turns(backend)) < found_view:
                                state["objects"] = []
                            else:
                                # A new track must be associated by ObjectMemory.
                                state["objects"][0]["object_id"] = "chair-return:tracker"
                        return state
                owner.object_observation.client_factory = lambda: SearchScene(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False,
                        duration_s=12, activity_s=.15, announce=True)
                    await eventually(lambda: not owner.skills.active, timeout=16)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    assert len(turns(backend)) == (2 if found_view is None else found_view)
                    assert [p["angle_deg"] for p in turns(backend)] == [15, -30][:(2 if found_view is None else found_view)]
                    assert sum(a == "v3.command.navigate" for a, _ in backend.calls) == 1
                    attempts = owner.world.read("skill:run:"+run["run_id"], "visits").value["attempts"]
                    assert len(attempts) == 1
                    assert attempts[0]["status"] == ("UNCONFIRMED" if found_view is None else "COMPLETED")
                    notes = [f for f in owner.world.snapshot().facts.values() if f.attribute == "home_visit"]
                    assert len(notes) == int(found_view is not None)
                    assert sum(text.startswith("Ezt a tárgyat látom:") for text in played) == len(notes)
                    if notes:
                        evidence = notes[0].value["evidence"]["inspection"]
                        assert evidence["matched_target"]["track_id"] == "chair-return:tracker"
                        assert evidence["target_observed"]
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
    # Replay the closed local selection boundary from its persisted inputs.
    from tools.golden_life import replay_policy
    rows = [json.loads(line) for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines()]
    assert replay_policy(rows)["verdict"] == "MATCH"


@pytest.mark.parametrize("during", ["turn", "observation"])
def test_stop_during_search_fences_late_view_receipts_and_success(tmp_path, during):
    entered, release = threading.Event(), threading.Event()
    class SearchBackend(HomeBackend):
        def execute(self, action, **parameters):
            if action == "motion.turn_by" and during == "turn":
                entered.set()
                release.wait(5)
            return super().execute(action, **parameters)

    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=SearchBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                class EmptyInspection(HomeScene):
                    def snapshot(self):
                        state = super().snapshot()
                        activity = ((owner.brain.snapshot()["primary_goal"] or {}).get("life") or {}).get("activity") or {}
                        if activity.get("skill") == "inspect_object":
                            state["objects"] = []
                        return state
                owner.object_observation.client_factory = lambda: EmptyInspection(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=20, announce=False)
                    await eventually(lambda: entered.is_set() if during == "turn" else bool(turns(backend)), timeout=9)
                    stopped = asyncio.create_task(sdk.stop())
                    await asyncio.sleep(.1)
                    release.set()  # A late successful native return cannot complete the revoked node.
                    await stopped
                    await eventually(lambda: not owner.skills.active)
                    count = len(backend.calls)
                    await asyncio.sleep(.4)
                    assert len(backend.calls) == count
                    assert not any(f.attribute == "home_visit" for f in owner.world.snapshot().facts.values())
                    assert not backend.active and not owner.object_observation.active
                    assert (await sdk.skill.status(run["run_id"]))["state"] == "CANCELLED"
                finally:
                    release.set()
                    done.set()
                    await polling
    asyncio.run(scenario())


def test_host_view_boundary_rejects_delayed_image_and_range():
    """Replay the host evidence boundary without trusting child search status."""
    from robot_skills.visit_object import Task
    activity = dict(skill="inspect_object", activity_id="inspect-a", selected_ns=10,
                    target_evidence=dict(landmark_id="landmark-a", label="chair"))
    source = dict(vision_generation="camera", tracker_generation="tracker", odometry_epoch={"generation": 1})
    target = dict(landmark_id="landmark-a", track_id="chair:tracker", **source)
    state = {}
    Task.receipt(state, activity, "motion.turn_by", {}, "STARTED", None, 100)
    Task.receipt(state, activity, "motion.turn_by", {}, "RETURNED", {"status": "COMPLETED"}, 200)
    for image, scan, expected in ((150, 210, False), (210, 150, False), (210, 210, True)):
        obj = dict(object_id="chair:tracker", label="chair", image_measurement_ns=image, range_scan_ns=scan)
        scene = dict(processed_image={"measurement_ns": image}, **source)
        Task.observe(state, activity, scene, {"observed_monotonic_ns": 220}, [obj], 220, visit_target=target)
        assert bool((state.get("pending_inspection") or {}).get("target_observed")) is expected
    Task.receipt(state, activity, "motion.turn_by", {}, "STARTED", None, 230)
    assert "pending_inspection" not in state
    Task.receipt(state, activity, "motion.turn_by", {}, "RETURNED", {"status": "BLOCKED"}, 240)
    Task.observe(state, activity, scene, {}, [obj], 250, visit_target=target)
    assert "pending_inspection" not in state and state["inspection_failure"] == "VIEWPOINT_MOTION_NOT_COMPLETED"


def test_search_deadline_during_finite_turn_requests_stop(tmp_path):
    entered, release = threading.Event(), threading.Event()
    class HeldTurn(HomeBackend):
        def execute(self, action, **parameters):
            if action == "motion.turn_by":
                entered.set()
                release.wait(5)
            return super().execute(action, **parameters)

    async def scenario():
        async with robot_service(tmp_path, backend_factory=HeldTurn) as (owner, backend, sdk):
            await setup_home(owner, backend)
            backend.empty_scene = True
            run = await sdk.skill.run("inspect_object", entity_id="object_landmark:missing",
                                     timeout_s=4, settle_s=0)
            try:
                await eventually(entered.is_set, timeout=4)
                backend.stop_seen.clear()
                await eventually(backend.stop_seen.is_set, timeout=2)
                release.set()
                await eventually(lambda: not owner.skills.active)
                count = len(backend.calls)
                await asyncio.sleep(.2)
                assert len(backend.calls) == count and len(turns(backend)) <= 1
                assert not backend.active
                assert (await sdk.skill.status(run["run_id"]))["state"] == "CANCELLED"
            finally:
                release.set()
    asyncio.run(scenario())
