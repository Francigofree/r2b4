"""Hierarchical tasks reuse the production Brain/SDK/worker path, without motors."""
import asyncio
import json
import threading
import time

import pytest

from tests.packs.feature.test_home_life import HomeBackend, HomeScene, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from r2b4_orchestration.skill_library import SkillLibrary
from r2b4_orchestration.robot_sdk import AsyncRobotSDK


def test_catalog_dependencies_are_lower_level_and_missing_or_cyclic_edges_are_rejected(tmp_path):
    root = tmp_path / "robot_skills"
    root.mkdir()
    for metadata in ({"task": {"level": 2, "uses": ["missing"]}},
                     {"task": {"level": 2, "uses": ["task"]}}):
        (root / "basic.json").write_text(json.dumps(metadata))
        with pytest.raises(ValueError, match="lower level"):
            SkillLibrary(root)


@pytest.mark.parametrize("nested", [False, True])
def test_finite_visit_uses_standalone_recipe_and_retains_invocation_on_nested_sdk_call(tmp_path, nested):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            if nested:
                await sdk.skill.create("my_home_task", '''async def run(robot):
    visit = await robot.skill.invoke("visit_object", entity_id="object:chair-1:tracker", timeout_s=6, announce=False)
    await robot.skill.invoke("wait", duration_s=0)
    return visit
''')
                # The public invocation name differs from the Brain recipe.
                from tests.packs.feature.test_hyperactive_life import ROOT
                owner.skill_library.create("wait", (ROOT / "robot_skills/wait.py").read_text())
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("my_home_task" if nested else "visit_object",
                    **({} if nested else dict(entity_id="object:chair-1:tracker", timeout_s=6, announce=False)))
                await eventually(lambda: not owner.skills.active, timeout=9)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                assert result["result"]["visits_completed"] == 1
                assert result["result"]["visits_announced"] == 0
                assert result["result"]["scope"] == "OBJECT_VISIT"
                assert not any(a == "v3.command.explore" for a, _ in backend.calls)
                assert sum(a == "v3.command.navigate" for a, _ in backend.calls) == 1
                plans = [e.to_jsonable()["task_graph"] for e in owner.brain.history() if e.kind == "LIFE_PLAN_CREATED"]
                assert any(p["method_id"] == "skill.visit_object" for p in plans)
                attempts = owner.world.read("skill:run:" + run["run_id"], "visits").value["attempts"]
                assert len(attempts) == 1 and attempts[0]["status"] == "COMPLETED"
                assert not backend.active and not owner.measurements.handles and not owner.object_observation._sessions
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_finite_visit_never_substitutes_another_instance_or_reports_timeout_as_success(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("visit_object", entity_id="object:other-chair", timeout_s=.8, announce=False)
                await eventually(lambda: not owner.skills.active, timeout=5)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "FAILED" and "OBJECT_VISIT_NOT_COMPLETED" in result["error"]
                assert not backend.calls
                assert not owner.world.read("skill:run:" + run["run_id"], "visits").observation
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_nested_failure_releases_objective_and_late_old_results_cannot_abort_next_task(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            await sdk.skill.create("recover_task", '''async def run(robot):
    try:
        await robot.skill.invoke("visit_object", entity_id="object:missing", timeout_s=.5, announce=False)
    except RuntimeError as exc:
        if "OBJECT_VISIT_NOT_COMPLETED" not in str(exc): raise
    return await robot.skill.invoke("visit_object", entity_id="object:chair-1:tracker", timeout_s=6, announce=False)
''')
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("recover_task")
                await eventually(lambda: sum(e.kind == "LIFE_STARTED" for e in owner.brain.history()) == 2, timeout=5)
                events = [e.to_jsonable() for e in owner.brain.history()]
                first = next(e for e in events if e["kind"] == "LIFE_STARTED")
                old_activity = next(e["life"]["activity"]["activity_id"] for e in events if e["kind"] == "LIFE_ACTIVITY_SELECTED")
                bound = AsyncRobotSDK(sdk.socket_path, root=tmp_path, invocation_id=run["run_id"])
                try:
                    with pytest.raises(RuntimeError, match="LIFE_EXECUTION_IDENTITY_MISMATCH"):
                        await bound.call("brain.life.abort", execution_id=first["life"]["execution_id"], reason="late")
                    with pytest.raises(RuntimeError, match="LIFE_ACTIVITY_IDENTITY_MISMATCH"):
                        await bound.call("brain.life.complete", activity_id=old_activity)
                finally:
                    await bound.close()
                await eventually(lambda: not owner.skills.active, timeout=9)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED" and result["result"]["visits_completed"] == 1, result
                assert any(e.kind == "LIFE_ABORTED" for e in owner.brain.history())
                assert sum(a == "v3.command.navigate" for a, _ in backend.calls) == 1
                assert not backend.active and not owner.measurements.handles and not owner.object_observation._sessions
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


class ReturnBackend(HomeBackend):
    return_problem = None

    def read(self, resource):
        state = super().read(resource)
        returning = self.calls and self.calls[-1][0] == "v3.command.navigate" and self.calls[-1][1]["x_m"] == 0
        if resource == "v3.status" and returning and self.return_problem == "hold" and time.monotonic() - self.nav_started <= .25:
            state["navigation"].update(status="IDLE", reason="NAV2_PENDING")
            state.update(safety_decision="STOP", safety_reason="ACTUATION_REVOKED", enabled=False)
            state["estimate"]["localization_quality"]["global_position"] = "LOST"
        if resource == "v3.status" and returning and time.monotonic() - self.nav_started > .25:
            if self.return_problem in {"native_success", "native_success_stale", "native_success_far", "native_pending"}:
                state["navigation"].update(status="IDLE", reason=("NAV2_PENDING" if self.return_problem == "native_pending"
                                                                  else "NAV2_SUCCESS_UNCONFIRMED"))
                state.update(safety_decision="STOP", safety_reason="ACTUATION_REVOKED", enabled=False)
                fix = state["monotonic_ns"] - (1_000_000_000 if self.return_problem == "native_success_stale" else 1_000_000)
                state["estimate"]["localization_quality"].update(global_fix_last_accepted_ns=fix)
            for name in ("local_pose", "global_pose"):
                if self.return_problem in {"native_success", "native_success_stale", "native_success_far", "native_pending"}:
                    state["estimate"][name]["x_m"] += .4 if self.return_problem == "native_success_far" else .063
                    state["estimate"][name]["yaw_rad"] += .125
                if self.return_problem == "distance":
                    state["estimate"][name]["x_m"] += .4
                if self.return_problem == "heading":
                    state["estimate"][name]["yaw_rad"] += 1
            if self.return_problem == "scope":
                state["estimate"]["localization_quality"]["generation"] += 1
            if self.return_problem == "fault":
                state.update(fault_layer="PICO", safety_decision="FAULT")
        return state

    def slam_status(self):
        state = super().slam_status()
        returning = self.calls and self.calls[-1][0] == "v3.command.navigate" and self.calls[-1][1]["x_m"] == 0
        if returning and self.return_problem == "map":
            state["bridge"]["map_id"] = "slam:"+"b"*32
        if returning and self.return_problem == "slam":
            state["bridge"]["bridge_generation"] = 2
        return state


@pytest.mark.parametrize("problem", [None, "hold", "native_success", "native_success_stale", "native_success_far",
                                     "native_pending", "distance", "heading", "scope", "fault", "map", "slam"])
def test_home_normal_window_returns_full_origin_and_requires_fresh_arrival(tmp_path, problem):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=ReturnBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            backend.return_problem = problem
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=3.5, activity_s=.15, announce=False, return_timeout_s=3)
                await eventually(lambda: not owner.skills.active, timeout=10)
                result = await sdk.skill.status(run["run_id"])
                failed = problem not in {None, "hold", "native_success"}
                assert result["state"] == ("FAILED" if failed else "SUCCEEDED"), result
                navigations = [p for a, p in backend.calls if a == "v3.command.navigate"]
                assert navigations[-1]["x_m"] == navigations[-1]["y_m"] == 0
                assert navigations[-1]["yaw_rad"] == .4 and navigations[-1]["expected_runtime_pid"] == 123
                assert navigations[-1]["frame_id"] == "R2B4_BOOT_ROBOT_MAP"
                if failed:
                    expected = ("DURATION_LIMIT" if problem in {"native_success_stale", "native_success_far", "native_pending"}
                                else "RUNTIME_FAULT" if problem == "fault" else "ORIGIN")
                    assert expected in result["error"]
                    assert owner.brain.snapshot()["primary_goal"]["life"]["return_outcome"]["status"] == "FAILED"
                else:
                    returned = result["result"]["return"]
                    assert returned["result"]["arrival_verified"] is True
                    if problem == "native_success":
                        assert returned["result"]["distance_m"] == pytest.approx(.063)
                        assert returned["result"]["heading_error_rad"] == pytest.approx(.125)
                        assert "goal_tolerance_m" not in navigations[-1]
                        assert "yaw_tolerance_rad" not in navigations[-1]
                    assert result["result"]["report"]["visits"]
                    assert owner.brain.snapshot()["primary_goal"]["life"]["phase"] == "CLOSED"
                assert not backend.active and not owner.measurements.handles and not owner.object_observation._sessions
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_home_returns_to_slam_origin_despite_accumulated_local_odometry_drift(tmp_path):
    class DriftingBackend(HomeBackend):
        def read(self, resource):
            state = super().read(resource)
            if resource == "v3.status" and self.calls:
                # The SLAM pose remains correct while odometry has drifted.
                state["estimate"]["local_pose"]["x_m"] += .6
                state["estimate"]["local_pose"]["y_m"] -= .8
                state["estimate"]["map_to_odom"].update(x_m=-.6, y_m=.8)
            return state

    async def scenario():
        async with robot_service(tmp_path, backend_factory=DriftingBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            backend.empty_scene = True
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=.8, activity_s=10,
                    announce=False, return_timeout_s=3)
                await eventually(lambda: not owner.skills.active, timeout=7)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                returned = result["result"]["return"]["result"]
                assert returned["arrival_verified"] is True and returned["distance_m"] <= .2
                assert returned["origin_frame_id"] == "R2B4_BOOT_ROBOT_MAP"
                navigations = [p for a,p in backend.calls if a == "v3.command.navigate"]
                assert len(navigations) == 1
                assert (navigations[0]["x_m"], navigations[0]["y_m"], navigations[0]["yaw_rad"]) == (0, 0, .4)
                assert not backend.active and not owner.measurements.handles
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_stop_after_window_end_prevents_closing_motion(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            closed, release = threading.Event(), threading.Event()
            dispatch = owner.dispatch
            def blocked_close(request):
                result = dispatch(request)
                if request.get("action") == "brain.life.close":
                    closed.set()
                    assert release.wait(3)
                return result
            owner.dispatch = blocked_close
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=.8, activity_s=10, announce=False)
                await eventually(closed.is_set, timeout=5)
                count = len(backend.calls)
                await sdk.stop()
                release.set()
                await eventually(lambda: not owner.skills.active)
                assert len(backend.calls) == count
                assert not any(e.kind == "LIFE_ACTIVITY_SELECTED" and e.to_jsonable()["life"]["activity"]["skill"] == "return_to_origin"
                               for e in owner.brain.history())
                assert not backend.active and not owner.measurements.handles
            finally:
                release.set()
                done.set()
                await polling
    asyncio.run(scenario())


def test_home_releases_own_discovery_before_return_and_preserves_other_observer(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            backend.empty_scene = True
            opened = set()
            return_observers = []
            dispatch = owner.dispatch
            def observe_requests(request):
                action = request.get("action")
                parameters = request.get("parameters") or {}
                if action == "behavior.start" and parameters.get("name") == "return_to_origin":
                    return_observers.append(set(opened))
                result = dispatch(request)
                if action == "objects.open":
                    opened.add(result["handle"])
                elif action == "objects.close":
                    opened.discard(parameters["handle"])
                return result
            owner.dispatch = observe_requests
            async with sdk.objects() as independent:
                await independent.snapshot()
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", duration_s=.8, activity_s=10,
                        announce=False, return_timeout_s=3)
                    await eventually(lambda: not owner.skills.active, timeout=7)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    assert return_observers == [{independent.handle}]
                    assert (await independent.snapshot())["objects"] == []
                    assert opened == {independent.handle}
                finally:
                    done.set()
                    await polling
            assert not opened
    asyncio.run(scenario())


def test_host_closing_deadline_rejects_late_request_before_new_motion(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            dispatch = owner.dispatch
            def expired_close(request):
                result = dispatch(request)
                if request.get("action") == "brain.life.close":
                    owner.life.clock_ns = lambda: time.monotonic_ns() + 10_000_000_000
                return result
            owner.dispatch = expired_close
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("home_life", duration_s=.7, activity_s=10, announce=False, return_timeout_s=2)
                await eventually(lambda: not owner.skills.active, timeout=5)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "FAILED" and "HOME_CLOSING_DEADLINE_EXPIRED" in result["error"]
                assert not any(a == "v3.command.navigate" and p["x_m"] == 0 for a, p in backend.calls)
                assert not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("scene_mode", ["already_near", "new_track"])
def test_visit_accepts_useful_view_and_owner_associated_reobservation(tmp_path, scene_mode):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            class Scene(HomeScene):
                def snapshot(self):
                    state = super().snapshot()
                    if scene_mode == "already_near":
                        state["objects"][0]["position_odom_m"] = [1.25, 0.]
                    else:
                        goal = owner.brain.snapshot()["primary_goal"] or {}
                        activity = (goal.get("life") or {}).get("activity") or {}
                        if activity.get("type") == "home_object_inspection":
                            state["objects"][0]["object_id"] = "chair-new:tracker"
                    return state
            owner.object_observation.client_factory = lambda: Scene(backend)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("visit_object", entity_id="object:chair-1:tracker", timeout_s=7, announce=False)
                await eventually(lambda: not owner.skills.active, timeout=10)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                assert result["result"]["visits_completed"] == 1
                note = owner.world.read(next(f.entity_id for f in owner.world.snapshot().facts.values() if f.domain == "object_landmark"), "home_visit").value
                if scene_mode == "already_near":
                    assert not backend.calls
                    assert note["evidence"]["approach"]["result"]["distance_m"] == pytest.approx(1.25)
                else:
                    assert note["evidence"]["inspection"]["matched_target"]["track_id"] == "chair-new:tracker"
                assert not backend.active and not owner.measurements.handles and not owner.object_observation._sessions
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
