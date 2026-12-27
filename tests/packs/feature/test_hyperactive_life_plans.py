"""S4 plans on the real SDK/socket/worker/Brain path; no physical devices."""
import asyncio
from copy import deepcopy
import json
import time

import pytest

from r2b4_orchestration.outcome_learning import read_learning_snapshot
from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from r2b4_orchestration.world_model import ValidityScope
from tests.packs.feature.test_hyperactive_life import configure, poll, ROOT
from tests.packs.feature.test_hyperactive_life_memory import PlaceBackend
from tests.packs.feature.test_hyperactive_life_perception import SceneClient
from tests.packs.feature.test_persistent_map_memory import MAP, REVISION, FRAME
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_skill_audio import audio_stack
from tools.golden_life import evaluate, replay_policy


class PlanBackend(PlaceBackend):
    actions = PlaceBackend.actions | {"v3.command.follow_person"}
    capability_names = PlaceBackend.capability_names | actions

    def __init__(self, root):
        super().__init__(root)
        self.person_visible = False
        self.object_visible = True
        self.block_first_nav = False
        self.nav_duration = .35
        self.stop_problem = None

    def read(self, resource):
        previous_x = self.x
        state = super().read(resource)
        if resource != "v3.status":
            return state
        if self.active:
            action = self.calls[-1][0]
            if action == "v3.command.follow_person":
                state["mission"]["mode"] = "FOLLOW_PERSON"
            if action == "v3.command.navigate" and (time.monotonic()-self.started < self.nav_duration
                    or self.block_first_nav and len(self.calls) == 1):
                state["navigation"]["status"] = "ACTIVE"
                self.x = previous_x
        elif self.person_visible and len(self.calls) == 1 and self.stop_problem:
            if self.stop_problem == "epoch":
                state["estimate"]["localization_quality"]["generation"] += 1
            elif self.stop_problem == "fault":
                state.update(fault_layer="PICO", safety_decision="FAULT")
            elif self.stop_problem == "stale":
                state["monotonic_ns"] -= 2_000_000_000
            elif self.stop_problem == "output":
                state["left_output"] = .1
        return state


class PlanScene(SceneClient):
    def snapshot(self):
        state = super().snapshot()
        now = state["observed_monotonic_ns"]
        state["processed_image"] = {"measurement_ns": now-20_000_000}
        state["objects"][0]["object_id"] = "chair-1:tracker"
        if not self.backend.object_visible:
            state["objects"] = []
        state["tracks"] = [dict(track_id="person-7:tracker", x_m=4., y_m=3., confidence=.9,
            measurement_monotonic_ns=now, prediction_valid_until_ns=now+350_000_000,
            estimate_status="OBSERVED")] if self.backend.person_visible else []
        return state


class PersonObserver:
    """Only the detector demand is controlled; the installed follow skill runs."""
    capability_names = {"observe.open", "observe.close"}

    def __init__(self):
        self.handles = set()

    def call(self, action, params, *, invocation_id):
        if action == "observe.open":
            self.handles.add(invocation_id)
            return {"status": "READY", "handle": invocation_id, "clock_domain": "host_monotonic"}
        self.handles.discard(invocation_id)
        return {"status": "CLOSED"}

    def close_invocation(self, invocation):
        self.handles.discard(invocation)

    def close(self):
        self.handles.clear()


class LiveObjectBackend(PlanBackend):
    def read(self, resource):
        state = super().read(resource)
        if resource == "v3.status":
            state["estimate"]["local_pose"].update(x_m=0., y_m=0., yaw_rad=0.)
        return state


async def setup_plan(owner, backend, target):
    await configure(owner)
    for name in ("go_to_place", "approach_object", "follow_person"):
        owner.skill_library.create(name, (ROOT/"robot_skills"/(name+".py")).read_text())
    owner._slam_status_reader = lambda root: backend.localization()[1]
    owner.ingest_status(backend.read("v3.status"), runtime_pid=123, slam_status=backend.localization()[1])
    if target == "place":
        owner.spatial.remember_place(entity_id="place:goal", name="Known viewpoint", request_id="goal")
    else:
        owner.world.observe("object_landmark:chair", "location",
            dict(frame_id=FRAME, x_m=5., y_m=2., label="chair", state="STATIONARY",
                 track_id="chair-1:tracker", motion_authority=False), domain="object_landmark",
            measurement_time_ns=time.monotonic_ns(), confidence=1, source="object_memory",
            validity_scope=ValidityScope(frame_id=FRAME, map_id=MAP, map_revision=REVISION))
        owner.spatial.sync_world()
    backend.x = 1.
    owner.skill_observation = PersonObserver()
    owner.object_observation.client_factory = lambda: PlanScene(backend)


def journal(root):
    return [json.loads(line) for line in (root/"runtime/public_world/events.ndjson").read_text().splitlines()]


@pytest.mark.parametrize("person", [False, True])
def test_fresh_scene_approaches_and_names_object_or_greets_bound_person_without_saved_map(tmp_path, person):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LiveObjectBackend) as (owner, backend, sdk):
            await setup_plan(owner, backend, "place")
            owner._slam_status_reader = lambda root: {"running": False}
            backend.person_visible = person
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=2.8, activity_s=.25, announce=True)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                selected = [e.to_jsonable()["life"]["activity"] for e in owner.brain.history()
                            if e.kind == "LIFE_ACTIVITY_SELECTED"]
                completed = [e.to_jsonable()["life"]["activity"] for e in owner.brain.history()
                             if e.kind == "LIFE_ACTIVITY_COMPLETED"]
                if person:
                    interaction = next(a for a in selected if a["skill"] == "follow_person")
                    assert interaction["parameters"]["target_track_id"] == "person-7:tracker"
                    assert any(a["skill"] == "follow_person" for a in completed)
                else:
                    interaction = next(a for a in selected if a["skill"] == "approach_object")
                    assert interaction["target"] == "object:chair-1:tracker"
                    approach = next(a for a in completed if a["skill"] == "approach_object")
                    assert approach["outcome"]["result"]["target"] == "FRESH_TRACKED_LOCATION"
                    assert any(a.get("node_id") == "inspect" and a["outcome"]["target_observed"] for a in completed)
                    _, goal = next(call for call in backend.calls if call[0] == "v3.command.navigate")
                    assert goal["frame_id"] == "R2B4_ODOM_LOCAL"
                    assert (goal["x_m"], goal["y_m"]) == pytest.approx((1., 0.))
                assert not backend.active
            finally:
                done.set()
                await polling
    with audio_stack(tmp_path, llm_enabled=False) as (_, _, calls):
        asyncio.run(scenario())
    speech = [s for kind, s in calls if kind == "played"]
    assert sum("Szia!" in s for s in speech) == int(person)
    if not person:
        assert any("szék" in s and "Közelebb megyek" in s for s in speech)
    rows = journal(tmp_path)
    assert evaluate(rows)["s1_scope"]["verdict"] == "PASS"
    assert replay_policy(rows)["verdict"] == "MATCH"


def test_version_matched_owner_experience_changes_the_eligible_objective():
    from r2b4_orchestration.life_policy import choose_opportunity
    now = time.monotonic_ns()
    life = dict(started_ns=now, activity_s=20, memory_context=dict(
        objects=[dict(entity_id="object:chair", distance_m=3.)],
        places=[dict(entity_id="place:desk", distance_m=1.)]))
    assert choose_opportunity(life, now)["skill"] == "approach_object"
    life["memory_context"]["learning"] = {"methods": [["life.object_approach", "1", 0, 30, 0]]}
    assert choose_opportunity(life, now)["skill"] == "go_to_place"
    life["memory_context"]["learning"]["methods"][0][1] = "old-version"
    assert choose_opportunity(life, now)["skill"] == "approach_object"


def test_repeated_exploration_reports_a_real_result_without_repeating_the_same_intent(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=PlanBackend) as (owner, backend, sdk):
            await configure(owner)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=2.6, activity_s=.15,
                                          observe_environment=False, announce=True)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                assert len(backend.calls) >= 3
            finally:
                done.set()
                await polling
    with audio_stack(tmp_path, llm_enabled=False) as (_, _, calls):
        asyncio.run(scenario())
    spoken = [speech for kind, speech in calls if kind == "played"]
    assert sum("Folytatom a környezet felfedezését" in s for s in spoken) == 1
    assert sum("Az előző felfedező szakaszt befejeztem" in s for s in spoken) == 1
    rows = journal(tmp_path)
    assert evaluate(rows)["s1_scope"]["verdict"] == "PASS"
    assert replay_policy(rows)["verdict"] == "MATCH"


@pytest.mark.parametrize("target", ["object", "place"])
def test_environment_objective_executes_multiple_verified_nodes_on_one_goal(tmp_path, target):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=PlanBackend) as (owner, backend, sdk):
            await setup_plan(owner, backend, target)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=1.7, activity_s=.2, announce=False)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                events = [e.to_jsonable() for e in owner.brain.history()]
                chosen = [e["life"]["activity"] for e in events if e["kind"] == "LIFE_ACTIVITY_SELECTED"]
                first = next(a for a in chosen if a["skill"] == ("approach_object" if target == "object" else "go_to_place"))
                second = next(a for a in chosen if a.get("plan_id") == first["plan_id"] and a["node_id"] == "inspect")
                assert second["skill"] == "observe_objects" and first["activity_id"] != second["activity_id"]
                assert second.get("target") == ("object_landmark:chair" if target == "object" else None)
                assert any(e["kind"] == "LIFE_PLAN_COMPLETED" and e["life"]["plan"]["plan_id"] == first["plan_id"] for e in events)
                snapshot = read_learning_snapshot(owner.world)
                assert any(row[0] == "life."+first["type"] and row[2] >= 2 for row in snapshot.methods)
                assert not backend.active
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    rows = journal(tmp_path)
    assessment = evaluate(rows)
    assert assessment["s1_scope"]["verdict"] == "PASS", assessment
    assert assessment["s4_scope"]["verdict"] == "PASS", assessment
    assert assessment["s4_scope"]["verified_multistep_plans"]
    assert replay_policy(rows)["verdict"] == "MATCH"
    altered = deepcopy(rows)
    created = next(r for r in altered if r["kind"] == "brain" and r["value"]["kind"] == "LIFE_PLAN_CREATED")
    created["value"]["task_graph"]["nodes"][0]["on_success"] = None
    assert evaluate(altered)["s4_scope"]["verdict"] == "FAIL"


def test_disappearing_object_revises_the_pending_inspection_instead_of_claiming_it(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=PlanBackend) as (owner, backend, sdk):
            await setup_plan(owner, backend, "object")
            backend.nav_duration = 1.1
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=2.2, activity_s=.2, announce=False)
                await eventually(lambda: backend.active and backend.calls[-1][0] == "v3.command.navigate")
                backend.object_visible = False
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                events = [e.to_jsonable() for e in owner.brain.history()]
                assert any(e["kind"] == "LIFE_PLAN_REVISED" and e["reason"] == "INSPECTION_TARGET_NOT_VISIBLE" for e in events)
                assert not any(e["kind"] == "LIFE_ACTIVITY_COMPLETED" and e["life"]["activity"]["type"] == "object_inspection" for e in events)
                revision = next(e for e in events if e["kind"] == "LIFE_PLAN_REVISED")
                assert any(e["kind"] == "LIFE_ACTIVITY_SELECTED" and e["sequence"] > revision["sequence"]
                           and e["life"]["activity"]["type"] != "object_inspection" for e in events)
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    rows = journal(tmp_path)
    assert replay_policy(rows)["verdict"] == "MATCH"
    assert any(r["reason"] == "INSPECTION_TARGET_NOT_VISIBLE"
               for r in evaluate(rows)["s4_scope"]["verified_environment_revisions"])


@pytest.mark.parametrize("target_changed", [False, True])
def test_person_priority_cancels_then_revalidates_resume_and_rejects_old_requests(tmp_path, target_changed):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=PlanBackend) as (owner, backend, sdk):
            await setup_plan(owner, backend, "place")
            backend.block_first_nav = True
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", duration_s=3.4, activity_s=.4, announce=False)
                await eventually(lambda: backend.active and backend.calls[-1][0] == "v3.command.navigate")
                previous = owner.brain.snapshot()["primary_goal"]["life"]["activity"]
                backend.person_visible = True
                await eventually(lambda: any(action == "v3.command.follow_person" for action, _ in backend.calls))
                assert backend.calls[1][1]["target_track_id"] == "person-7:tracker"
                client = AsyncRobotSDK(sdk.socket_path, root=tmp_path, invocation_id=run["run_id"])
                before = len(backend.calls)
                with client.activity_scope(previous["activity_id"]):
                    with pytest.raises(RuntimeError, match="LIFE_ACTIVITY_REQUEST_REVOKED"):
                        await client.call("behavior.room_cruise", max_duration_s=1)
                    with pytest.raises(RuntimeError, match="LIFE_ACTIVITY_REQUEST_REVOKED"):
                        await client.call("behavior.cancel")
                with pytest.raises(RuntimeError, match="LIFE_ACTIVITY_IDENTITY_MISMATCH"):
                    await client.call("brain.life.complete", activity_id=previous["activity_id"])
                assert len(backend.calls) == before
                if target_changed:
                    fact = owner.world.read("place:goal", "location").observation
                    owner.world.observe("place:goal", "location", fact.value, domain=fact.domain,
                        measurement_time_ns=time.monotonic_ns(), confidence=1, source=fact.source,
                        validity_scope=ValidityScope(frame_id=FRAME, map_id="slam:"+"c"*32, map_revision=REVISION))
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                events = [e.to_jsonable() for e in owner.brain.history()]
                if target_changed:
                    assert any(e["kind"] == "LIFE_PLAN_DISCARDED" and e["reason"] == "TARGET_KNOWLEDGE_CHANGED" for e in events)
                    assert not any(e["kind"] == "LIFE_PLAN_RESUMED" for e in events)
                    assert not backend.active
                    return
                resumed = next(e for e in events if e["kind"] == "LIFE_PLAN_RESUMED")
                following = [e["life"]["activity"] for e in events if e["kind"] == "LIFE_ACTIVITY_SELECTED"
                             and e["sequence"] > resumed["sequence"]]
                fresh = next(a for a in following if a.get("plan_id") == previous["plan_id"])
                assert fresh["node_id"] == previous["node_id"] and fresh["activity_id"] != previous["activity_id"]
                assert backend.calls[2][0] == "v3.command.navigate"
                assert not backend.active and not owner.skill_observation.handles
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    rows = journal(tmp_path)
    assert replay_policy(rows)["verdict"] == "MATCH"
    assessment = evaluate(rows)
    assert assessment["s1_scope"]["verdict"] == "PASS", assessment
    assert assessment["s4_scope"]["verdict"] == "PASS", assessment
    assert bool(assessment["s4_scope"]["verified_resumptions"]) == (not target_changed), assessment
    assert any(r["reason"] == "PERSON_PRIORITY" for r in assessment["s4_scope"]["verified_environment_revisions"])
    omitted = [r for r in rows if r["kind"] != "life_perception"]
    assert evaluate(omitted)["s4_scope"]["verdict"] == "NOT PROVEN"


@pytest.mark.parametrize("problem", ["epoch", "fault", "stale", "output", "stop", "stop_suspended", "cleanup"])
def test_interrupted_plan_never_resumes_after_unproven_release_or_revocation(tmp_path, problem):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=PlanBackend) as (owner, backend, sdk):
            await setup_plan(owner, backend, "place")
            backend.block_first_nav = True
            backend.stop_problem = problem
            if problem == "cleanup":
                owner.skill_library.update("go_to_place", '''
from r2b4_orchestration.spatial_navigation import navigate
async def run(robot, entity_id, **parameters):
    try:
        return await navigate(robot, entity_id, **parameters)
    finally:
        raise RuntimeError("CONTROLLED_CLEANUP_FAILURE")
''')
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", activity_s=.4, announce=False)
                await eventually(lambda: backend.active)
                if problem == "stop_suspended":
                    backend.person_visible = True
                    await eventually(lambda: any(action == "v3.command.follow_person" for action, _ in backend.calls))
                    await sdk.stop()
                elif problem == "stop":
                    await sdk.stop()
                else:
                    backend.person_visible = True
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == ("CANCELLED" if problem in {"stop", "stop_suspended"} else "FAILED"), result
                assert len(backend.calls) == (2 if problem == "stop_suspended" else 1) and not backend.active
                assert not any(e.kind == "LIFE_PLAN_RESUMED" for e in owner.brain.history())
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
