"""HOME H0/H1 across production SDK/socket/worker and controlled device owners."""
import asyncio
from contextlib import nullcontext
from copy import deepcopy
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from r2b4_orchestration.brain_core import BrainCore
from r2b4_orchestration.life_execution import LifeExecution
from r2b4_orchestration.life_policy import choose_activity
from robot_skills.home_life import choose_home_object
from r2b4_orchestration.world_model import PublicWorldModel
from r2b4_perception.person_protocol import compact_person_snapshot
from tests.packs.feature.test_hyperactive_life import LifeBackend, configure, poll, ROOT
from tests.packs.feature.test_hyperactive_life_perception import SceneClient
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually, WAITING_SOURCE
from tests.packs.feature.test_skill_audio import audio_stack


class HomeBackend(LifeBackend):
    actions = LifeBackend.actions | {"v3.command.navigate", "motion.turn_by"}
    capability_names = LifeBackend.capability_names | actions

    def __init__(self, root):
        super().__init__(root)
        self.x, self.y, self.yaw = 0., 0., .4
        self.nav_started = 0
        self.bad_arrival = False
        self.bad_distance = False
        self.missing_pose = False
        self.empty_scene = False
        self.hold_cruise = False
        self.cruise_status_problem = None

    def execute(self, action, **parameters):
        if action == "v3.command.navigate":
            self.nav_started = time.monotonic()
        if action == "motion.turn_by":
            self.calls.append((action, dict(parameters)))
            self.yaw += parameters["angle_deg"] * 3.141592653589793 / 180
            self.active = False
            return {"status": "COMPLETED"}
        return super().execute(action, **parameters)

    def read(self, resource):
        state = super().read(resource)
        if resource == "operator.status":
            state.update(capture_mode="full", capture_hz=5)
        if resource != "v3.status":
            return state
        if self.hold_cruise and self.active and self.calls[-1][0] == "v3.command.explore":
            state.update(safety_decision="STOP", safety_reason="ACTUATION_REVOKED",
                         enabled=False, left_output=0, right_output=0)
            if self.cruise_status_problem == "stale":
                state["monotonic_ns"] -= 2_000_000_000
            elif self.cruise_status_problem == "fault":
                state["fault_layer"] = "PICO"
        if self.active and self.calls[-1][0] == "v3.command.navigate":
            state["mission"]["mode"] = "NAVIGATE"
            if time.monotonic()-self.nav_started > getattr(self, "nav_duration", .25):
                goal = self.calls[-1][1]
                self.x, self.y = goal["x_m"], goal["y_m"]
                if self.bad_distance:
                    self.x += .4
                self.yaw = goal["yaw_rad"] + (1. if self.bad_arrival else 0)
                state["navigation"]["status"] = "COMPLETE"
        pose = dict(frame_id="R2B4_ODOM_LOCAL", x_m=self.x, y_m=self.y, yaw_rad=self.yaw)
        if self.missing_pose:
            pose.pop("yaw_rad")
        state["estimate"]["local_pose"] = pose
        state["estimate"]["global_pose"] = dict(pose, frame_id="R2B4_BOOT_ROBOT_MAP")
        state["estimate"]["map_to_odom"] = dict(frame_id="R2B4_BOOT_ROBOT_MAP", x_m=0., y_m=0., yaw_rad=0.)
        state["estimate"]["localization_quality"]["global_fix_last_accepted_ns"] = state["monotonic_ns"]-1
        state["estimate"]["localization_quality"]["pose_discontinuity"] = False
        return state

    def slam_status(self):
        return dict(running=True, children={"bridge": 999}, bridge=dict(pid=999, state="ACTIVE",
            observed_monotonic_ns=time.monotonic_ns(), bridge_generation=1, odometry_source_pid=1123,
            session_id=2, generation=1, map_messages=1, map_id="slam:"+"a"*32,
            map_revision=None, slam_mode="mapping"))


class HomeScene(SceneClient):
    def snapshot(self):
        state = super().snapshot()
        if getattr(self.backend, "visual_new_source", False):
            state.update(tracker_generation="new-tracker", vision_generation="new-camera")
        state["objects"][0]["object_id"] = "chair-1:tracker"
        # Match the live detector's accepted LIKELY observations and pass the
        # exact production wire projection, including empty-frame provenance.
        state["objects"][0]["confidence"] = .55
        state["processed_image"] = {"measurement_ns": state["observed_monotonic_ns"]-20_000_000}
        if self.backend.empty_scene:
            state["objects"] = []
        return compact_person_snapshot(SimpleNamespace(snapshot=lambda: state),
            state["observed_monotonic_ns"], objects=True)


class VisualOnlyScene(HomeScene):
    def snapshot(self):
        state = super().snapshot()
        obj = state["objects"][0]
        obj.update(object_id="tv-1:"+state["tracker_generation"], label="tv", confidence=.75,
                   position_odom_m=None, range_status="NO_DATA", range_measurement_ns=None,
                   range_scan_ns=None, range_valid_until_ns=None, prediction_valid_until_ns=None)
        if getattr(self.backend, "visual_image_ns", None) is not None:
            obj["image_measurement_ns"] = self.backend.visual_image_ns
        if getattr(self.backend, "visual_source_mismatch", False):
            state["tracker_generation"] = "replacement-tracker"
        if getattr(self.backend, "visual_low_confidence", False):
            obj["confidence"] = .3
        return state


async def setup_home(owner, backend):
    await configure(owner)
    for name in ("home_life", "visit_object", "inspect_object", "turn_by", "query_spatial", "return_to_origin", "approach_object", "speak", "report_home_run", "query_world"):
        owner.skill_library.create(name, (ROOT/"robot_skills"/(name+".py")).read_text())
    owner.object_observation.client_factory = lambda: HomeScene(backend)
    owner._slam_status_reader = lambda root: backend.slam_status()
    owner.ingest_status(backend.read("v3.status"), runtime_pid=123, slam_status=backend.slam_status())


@pytest.mark.parametrize("announce", [True, False])
def test_home_names_visual_only_object_during_cruise_without_claiming_visit(tmp_path, announce):
    played = []
    backend = None
    def play(text, *, cancel_event):
        if "Új, felkereshető" in text:
            time.sleep(.35)  # Incidental names must wait for this owned intent job.
        if text.startswith("Az imént"):
            played.append((text, backend.active, backend.calls[-1][0]))
        return "test-player"

    async def scenario():
        nonlocal backend
        with audio_stack(tmp_path, play=play):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, device, sdk):
                backend = device
                await setup_home(owner, backend)
                owner.object_observation.client_factory = lambda: VisualOnlyScene(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=2.5, activity_s=10, announce=announce)
                    if announce:
                        await eventually(lambda: any(e.kind == "HOME_VISUAL_NAME_PLAYED" for e in owner.brain.history()))
                        seen = owner.brain.snapshot()["primary_goal"]["life"]["communication"]["visual_last_played"]
                        backend.visual_image_ns = seen["observation"]["image_measurement_ns"]
                        backend.visual_new_source = True  # A new envelope/source cannot renew that old image.
                    await eventually(lambda: not owner.skills.active, timeout=7)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    life = owner.brain.snapshot()["primary_goal"]["life"]
                    assert life.get("communication", {}).get("visual_names", []) == (["tv"] if announce else [])
                    if announce:
                        evidence = life["communication"]["visual_last_played"]
                        assert evidence["status"] == "PLAYED" and evidence["job_id"]
                        assert evidence["observation"]["vision_generation"] == "camera"
                        assert evidence["observation"]["tracker_generation"] == "tracker"
                        assert evidence["observation"]["image_measurement_ns"] < evidence["requested_ns"]
                    assert len(played) == int(announce)
                    assert all(active and command == "v3.command.explore" for _, active, command in played)
                    assert not any(action == "v3.command.navigate" for action, _ in backend.calls)
                    assert not owner.world.read("object:tv-1:tracker", "location").observation
                    assert not owner.world.read("skill:run:"+run["run_id"], "visits").observation
                    assert result["result"]["visits_completed"] == 0
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
    records = [json.loads(line) for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines()]
    review_inputs = [row["value"] for row in records
                     if row["kind"] == "life_input" and row["value"]["action"] == "brain.life.review"]
    assert review_inputs and all(type(row["speech_available"]) is bool for row in review_inputs)
    assert any(row["speech_available"] for row in review_inputs) is announce
    if announce:
        assert played[0][0] == "Az imént ezt a tárgyat láttam: tévé. A távolságát nem tudtam meghatározni."


@pytest.mark.parametrize("problem", ["stale_image", "source_mismatch", "low_confidence"])
def test_home_visual_name_requires_original_fresh_qualified_image(tmp_path, problem):
    async def scenario():
        with audio_stack(tmp_path) as (_, _, audio):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                if problem == "stale_image":
                    backend.visual_image_ns = time.monotonic_ns()-2_000_000_000
                elif problem == "source_mismatch":
                    backend.visual_source_mismatch = True
                else:
                    backend.visual_low_confidence = True
                owner.object_observation.client_factory = lambda: VisualOnlyScene(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=1.2, activity_s=10)
                    await eventually(lambda: not owner.skills.active, timeout=6)
                    assert (await sdk.skill.status(run["run_id"]))["state"] == "SUCCEEDED"
                    assert not any(e.kind == "HOME_VISUAL_SPEECH_REQUESTED" for e in owner.brain.history())
                    assert not any("Az imént" in str(row) for row in audio)
                    assert any(action == "v3.command.explore" for action, _ in backend.calls)
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("failure", ["busy", "timeout", "uncertain"])
def test_home_optional_visual_audio_failure_preserves_cruise_without_played_claim(tmp_path, monkeypatch, failure):
    async def scenario():
        with audio_stack(tmp_path) as (_, requests, audio):
            request = requests.request
            attempts = []
            def unavailable(action, parameters, **kwargs):
                if action == "hri.speak" and parameters.get("text", "").startswith("Az imént"):
                    attempts.append(action)
                    if failure == "busy":
                        raise RuntimeError("HRI_AUDIO_BUSY")
                    if failure == "uncertain":
                        request(action, parameters, **kwargs)  # Accepted, possibly played, but its receipt is lost.
                        raise RuntimeError("HRI_VOICE_SERVICE_TIMEOUT")
                    return {"job_id": "controlled-timeout", "status": "QUEUED"}
                if action == "hri.job" and parameters.get("job_id") == "controlled-timeout":
                    return {"job_id": "controlled-timeout", "status": "TIMEOUT"}
                return request(action, parameters, **kwargs)
            monkeypatch.setattr(requests, "request", unavailable)
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                owner.object_observation.client_factory = lambda: VisualOnlyScene(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=3.2, activity_s=10)
                    await eventually(lambda: not owner.skills.active, timeout=6)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    events = list(owner.brain.history())
                    assert any(e.kind == "HOME_VISUAL_SPEECH_REQUESTED" for e in events)
                    assert not any(e.kind == "HOME_VISUAL_NAME_PLAYED" for e in events)
                    life = owner.brain.snapshot()["primary_goal"]["life"]
                    assert not life.get("communication", {}).get("visual_names")
                    assert len(attempts) >= 1 if failure == "busy" else len(attempts) == 1
                    if failure == "uncertain":
                        assert sum(row[0] == "played" and row[1].startswith("Az imént") for row in audio) == 1
                    assert sum(action == "v3.command.explore" for action, _ in backend.calls) == 1
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


def test_home_window_cancels_motion_before_waiting_for_visual_audio_cancel(tmp_path, monkeypatch):
    timing = {}
    visual_started = threading.Event()
    class TimedBackend(HomeBackend):
        def execute(self, action, **parameters):
            if action == "v3.command.stop" and self.active:
                timing["motion_stopped_ns"] = time.monotonic_ns()
            return super().execute(action, **parameters)
    def play(text, *, cancel_event):
        if text.startswith("Az imént"):
            visual_started.set()
            deadline = time.monotonic()+4
            while not cancel_event.is_set() and time.monotonic() < deadline:
                time.sleep(.005)
            assert cancel_event.is_set()
        return "test-player"

    async def scenario():
        with audio_stack(tmp_path, play=play) as (_, requests, _):
            request = requests.request
            def delayed_cancel(action, parameters, **kwargs):
                if action == "hri.cancel":
                    time.sleep(.3)
                result = request(action, parameters, **kwargs)
                if action == "hri.cancel":
                    timing["audio_cancel_response_ns"] = time.monotonic_ns()
                return result
            monkeypatch.setattr(requests, "request", delayed_cancel)
            async with robot_service(tmp_path, backend_factory=TimedBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                owner.object_observation.client_factory = lambda: VisualOnlyScene(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=1.5, activity_s=10)
                    await eventually(visual_started.is_set)
                    await eventually(lambda: not owner.skills.active, timeout=7)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    assert timing["motion_stopped_ns"] < timing["audio_cancel_response_ns"]
                    assert not owner.brain.snapshot()["primary_goal"]["life"].get("communication", {}).get("visual_names")
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("skill, changed_owner", [("home_life", "brain"), ("hyperactive_life", "policy"),
                                                ("home_life", "home_photos")])
def test_edited_loaded_life_owner_rejects_before_replacing_work(tmp_path, monkeypatch, skill, changed_owner):
    from r2b4_orchestration.life_execution import LifeExecution
    from r2b4_orchestration.life_policy import policy_identity, _source_modules

    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            await sdk.skill.create("wait_locally", WAITING_SOURCE)
            old = await sdk.skill.run("wait_locally")
            await eventually(lambda: owner.skills.status(old["run_id"])["state"] == "RUNNING")
            operations_before = list(backend.operations)
            identity = policy_identity()
            edited = Path(dict(_source_modules())[changed_owner].__file__)
            read_bytes = Path.read_bytes
            monkeypatch.setattr(Path, "read_bytes", lambda path:
                read_bytes(path) + b"\n# source edited after import\n" if path == edited else read_bytes(path))
            assert policy_identity() == identity  # Disk edits cannot relabel loaded code.
            with pytest.raises(RuntimeError, match="LIFE_OWNER_SOURCE_CHANGED:" + changed_owner):
                await sdk.skill.run(skill)
            assert owner.skills.status(old["run_id"])["state"] == "RUNNING"
            assert not backend.calls and backend.operations == operations_before
            assert not owner.measurements.handles
            assert not any(e.kind == "LIFE_STARTED" for e in owner.brain.history())
            # A request without an owner/source mismatch can be admitted again.
            monkeypatch.setattr(Path, "read_bytes", read_bytes)
            run = await sdk.skill.run("hyperactive_life", exercise_motion=False, observe_environment=False,
                                      duration_s=.2, activity_s=.1, announce=False)
            await eventually(lambda: not owner.skills.active)
            assert (await sdk.skill.status(run["run_id"]))["state"] == "SUCCEEDED"
    asyncio.run(scenario())


@pytest.mark.parametrize("hold_cruise", [False, True])
def test_home_ready_pose_full_visit_and_durable_note(tmp_path, hold_cruise):
    async def scenario():
        with audio_stack(tmp_path) as (_, _, audio):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                backend.hold_cruise = hold_cruise
                # The canonical owner may cancel before the review reply reaches
                # the worker. Let the child observe that terminal result first.
                child_saw_cancel = threading.Event()
                dispatch = owner.dispatch
                def delayed_yield(request):
                    result = dispatch(request)
                    if (request.get("resource") == "behavior.state"
                            and result.get("lifecycle") == "CANCELLED"
                            and result.get("reason") == "LIFE_REPLAN"):
                        child_saw_cancel.set()
                    if (request.get("action") == "brain.life.review"
                            and result.get("status") == "YIELD"):
                        assert child_saw_cancel.wait(2), "child did not observe canonical cancellation"
                    return result
                owner.dispatch = delayed_yield
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=5, activity_s=10, announce=True)
                    await eventually(lambda: not owner.skills.active, timeout=9)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "SUCCEEDED", result
                    events = [event.to_jsonable() for event in owner.brain.history()]
                    ready = next(e for e in events if e["kind"] == "LIFE_READY")
                    assert ready["origin"]["yaw_rad"] == .4
                    assert ready["life"]["origin_context"]["scope"] == "RUN_MAP"
                    assert ready["life"]["origin_context"]["persistent_map"]["mode"] == "mapping"
                    assert ready["life"]["origin_context"]["persistent_map"]["map_revision"] is None
                    assert ready["life"]["autonomous_started_ns"] >= ready["origin"]["observation_time_ns"]
                    assert any(e["kind"] == "LIFE_ACTIVITY_INTERRUPTED" and e["reason"] == "HOME_OBJECT_AVAILABLE"
                               for e in events)
                    interruption = next(e for e in events if e["kind"] == "LIFE_ACTIVITY_INTERRUPTED")
                    assert interruption["life"]["activity"]["outcome"]["stop_evidence"]["safety_reason"] == "NOT_ACTIVE"
                    requested = next(e for e in events if e["kind"] == "LIFE_YIELD_REQUESTED")
                    held = requested["life"]["yield_request"]["readiness"]
                    assert held["safety_decision"] == ("STOP" if hold_cruise else "ALLOW")
                    if hold_cruise:
                        assert held["safety_reason"] == "ACTUATION_REVOKED"
                    visit = next(e for e in events if e["kind"] == "LIFE_ACTIVITY_SELECTED"
                                 and e["life"]["activity"]["type"] == "home_object_visit")
                    assert visit["life"]["activity"]["readiness"]["safety_reason"] == "NOT_ACTIVE"
                    assert visit["life"]["sensor_evidence"]["devices"][0]["measurement_time_ns"] > held["monotonic_ns"]
                    visits = owner.world.read("skill:run:"+run["run_id"], "visits").to_jsonable()["value"]["attempts"]
                    assert len(visits) == 1 and visits[0]["status"] == "COMPLETED"
                    note = owner.world.read(next(f.entity_id for f in owner.world.snapshot().facts.values() if f.domain == "object_landmark"), "home_visit").to_jsonable()
                    assert note["value"]["name_hu"] == "szék"
                    assert owner.world.read("object:chair-1:tracker", "location").state.value == "LIKELY"
                    evidence = note["value"]["evidence"]
                    assert evidence["status"] == "PLAYED"
                    assert evidence["approach"]["result"]["arrival_verified"] is True
                    assert evidence["approach"]["result"]["distance_m"] == pytest.approx(1)
                    assert evidence["inspection"]["target_observed"] is True
                    assert sum(row == ("played", "Ezt a tárgyat látom: szék.") for row in audio) == 1
                    assert sum(action == "v3.command.navigate" for action, _ in backend.calls) == 1
                    saved = json.loads((tmp_path/"runtime/public_world/state.json").read_text())
                    restored = PublicWorldModel.from_state(saved, clock_epoch="next-boot")
                    assert restored.read(next(f.entity_id for f in restored.snapshot().facts.values() if f.domain == "object_landmark"), "home_visit").observation
                    assert not backend.active and not owner.measurements.handles
                    assert not owner.object_observation._sessions
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
    inputs = {}
    replayed = 0
    # Replay the closed journal, not the intentionally bounded live history.
    for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines():
        row = json.loads(line)
        if row.get("kind") != "brain":
            continue
        event = row["value"]
        if event["kind"] == "LIFE_ACTIVITY_INPUT":
            inputs[event["goal_id"]] = event["life"]
        if event["kind"] == "LIFE_ACTIVITY_SELECTED":
            activity = event["life"]["activity"]
            from r2b4_orchestration.life_execution import resolve_activity
            expected = resolve_activity(inputs[event["goal_id"]], activity["selected_ns"])[0]
            assert all(activity.get(key) == expected.get(key) for key in ("type", "skill", "parameters", "target"))
            replayed += 1
    assert replayed >= 4


@pytest.mark.parametrize("problem", ["stale", "fault"])
def test_home_held_activity_cannot_replan_from_invalid_runtime_status(tmp_path, problem):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                backend.hold_cruise = True
                backend.cruise_status_problem = problem
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=5, activity_s=10, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=9)
                    result = await sdk.skill.status(run["run_id"])
                    assert result["state"] == "FAILED", result
                    expected = {"LIFE_STATUS_STALE"} if problem == "stale" else {
                        "LIFE_RUNTIME_FAULT", "LIFE_BLOCKED_OUTCOME_UNPROVEN"}
                    assert any(reason in result["error"] for reason in expected)
                    assert not any(e.kind == "LIFE_YIELD_REQUESTED" for e in owner.brain.history())
                    assert not any(action == "v3.command.navigate" for action, _ in backend.calls)
                    assert not backend.active and not owner.measurements.handles
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("audio_mode", ["failed", "absent", "disabled"])
def test_home_visit_and_durable_note_do_not_depend_on_optional_audio(tmp_path, audio_mode):
    def failed_play(speech, *, cancel_event):
        raise RuntimeError("CONTROLLED_SPEAKER_FAILURE")

    async def scenario():
        with (audio_stack(tmp_path, play=failed_play) if audio_mode == "failed" else nullcontext()):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=4, activity_s=.15, announce=audio_mode != "disabled")
                    await eventually(lambda: not owner.skills.active, timeout=8)
                    state = await sdk.skill.status(run["run_id"])
                    assert state["state"] == "SUCCEEDED", state
                    assert state["result"]["visits_completed"] == 1
                    assert state["result"]["visits_announced"] == 0
                    report = state["result"]["report"]
                    assert len(report["visits"]) == 1 and not report["incomplete"]
                    assert report["text"] == "Felkerestem és megjegyeztem: 1 szék."
                    note = owner.world.read(next(f.entity_id for f in owner.world.snapshot().facts.values() if f.domain == "object_landmark"), "home_visit").to_jsonable()["value"]
                    assert note["status"] == "COMPLETED" and note["name_hu"] == "szék"
                    assert note["announcement"]["status"] == {"failed": "FAILED", "absent": "UNCONFIRMED", "disabled": "DISABLED"}[audio_mode]
                    assert note["evidence"]["approach"]["result"]["arrival_verified"] is True
                    assert note["evidence"]["inspection"]["target_observed"] is True
                    assert sum(action == "v3.command.navigate" for action, _ in backend.calls) == 1
                    restored = PublicWorldModel.from_state(json.loads((tmp_path/"runtime/public_world/state.json").read_text()), clock_epoch="next-boot")
                    assert restored.read(next(f.entity_id for f in restored.snapshot().facts.values() if f.domain == "object_landmark"), "home_visit").observation
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


def test_home_empty_new_view_completes_survey_and_continues(tmp_path):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                backend.empty_scene = True
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=1.5, activity_s=.15, announce=False)
                    await eventually(lambda: not owner.skills.active)
                    state = await sdk.skill.status(run["run_id"])
                    assert state["state"] == "SUCCEEDED", state
                    assert any(e.kind == "LIFE_ACTIVITY_COMPLETED"
                        and e.to_jsonable()["life"]["activity"]["type"] == "environment_survey"
                        for e in owner.brain.history())
                    assert not owner.world.read("skill:run:"+run["run_id"], "visits").observation
                    assert not backend.active and not owner.object_observation._sessions
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


def test_home_instance_continuity_does_not_repeat_a_changed_track_id():
    obj = dict(kind="live", entity_id="object:chair-new", track_id="chair-new", stationary=True,
               label="chair", x_m=2., y_m=0., distance_m=1., odometry_epoch={"odom_generation": 1})
    landmark = dict(entity_id="object_landmark:chair", track_id="chair-new", label="chair",
                    x_m=2., y_m=0., validity_scope={"map_id": "slam:room"}, odometry_epoch=obj["odometry_epoch"])
    life = dict(memory_context={"objects": [obj], "object_landmarks": [landmark], "home_attempts": []},
                environment={"state": "OBSERVING", "observed_monotonic_ns": 100,
                             "fresh_object_ids": ["chair-new"]})
    first = choose_home_object(life, 100)
    assert first["target"] == "object:chair-new"
    from r2b4_orchestration.life_execution import LifeExecution
    from r2b4_orchestration.object_memory import home_object_scope
    life["memory_context"]["home_attempts"] = [dict(target="object:chair-old", label="chair",
        x_m=2.1, y_m=0., scope=home_object_scope(obj), status="COMPLETED")]
    assert choose_home_object(life, 100) is None
    obj.update(x_m=4., distance_m=3.)
    assert choose_home_object(life, 100)["target"] == "object:chair-new"


@pytest.mark.parametrize("problem", ["missing_pose", "bad_arrival", "bad_distance"])
def test_home_cannot_claim_visit_from_incomplete_pose_or_wrong_heading(tmp_path, problem):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                setattr(backend, problem, True)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=4, activity_s=.15, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=8)
                    state = await sdk.skill.status(run["run_id"])
                    assert state["state"] == ("FAILED" if problem == "missing_pose" else "SUCCEEDED"), state
                    assert not any(f.attribute == "home_visit" for f in owner.world.snapshot().facts.values())
                    if problem == "missing_pose":
                        assert not backend.calls
                        assert not any(e.kind == "LIFE_READY" for e in owner.brain.history())
                    else:
                        attempts = owner.world.read("skill:run:" + run["run_id"], "visits").value["attempts"]
                        assert len(attempts) == 1 and attempts[0]["status"] == "BLOCKED"
                        assert attempts[0]["reason"] == "OBJECT_ARRIVAL_TOLERANCE_NOT_MET"
                        assert state["result"]["visits_completed"] == 0
                    assert not backend.active and not owner.measurements.handles
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("problem", ["empty", "unassociated"])
def test_home_inspection_needs_fresh_canonical_instance_association(tmp_path, problem):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                class BrokenInspection(HomeScene):
                    def snapshot(self):
                        state = super().snapshot()
                        primary = owner.brain.snapshot()["primary_goal"] or {}
                        activity = (primary.get("life") or {}).get("activity") or {}
                        if activity.get("type") == "home_object_inspection":
                            if problem == "empty":
                                state["objects"] = []
                            else:
                                state["vision_generation"] = "replacement-camera"
                                state["objects"][0]["position_odom_m"] = [8., 0.]
                        return state
                owner.object_observation.client_factory = lambda: BrokenInspection(backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=10, activity_s=.15, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=14)
                    state = await sdk.skill.status(run["run_id"])
                    assert state["state"] == "SUCCEEDED", state
                    assert state["result"]["visits_completed"] == 0
                    assert state["result"]["report"]["incomplete"][0]["reason"] == "OBJECT_NOT_REOBSERVED"
                    assert not any(f.attribute == "home_visit" for f in owner.world.snapshot().facts.values())
                    assert not backend.active
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())


def test_home_stop_and_nested_plan_restore_never_resume_old_run(tmp_path):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, activity_s=.15, announce=False)
                    await eventually(lambda: any(action == "v3.command.navigate" for action, _ in backend.calls))
                    saved = json.loads(json.dumps(owner.brain.export_state()))
                    assert saved["primary_goal"]["task_graph"]["constraints"]["life_objective"]["target_evidence"]
                    await sdk.stop()
                    await eventually(lambda: not owner.skills.active)
                    count = len(backend.calls)
                    restored = BrainCore(owner.brain.robot, owner.behaviors, owner.world)
                    restored.restore(deepcopy(saved))
                    assert restored.snapshot()["primary_goal"]["lifecycle"] == "INTERRUPTED"
                    json.dumps(restored.export_state())
                    with pytest.raises(RuntimeError, match="REVOKED"):
                        LifeExecution(restored).next_life_activity(run["run_id"])
                    bound = AsyncRobotSDK(sdk.socket_path, root=tmp_path, invocation_id=run["run_id"])
                    with pytest.raises(RuntimeError, match="REVOKED|ACTIVE_SKILL"):
                        await bound.call("brain.life.next")
                    await bound.close()
                    await asyncio.sleep(.2)
                    assert len(backend.calls) == count and not backend.active
                    assert not owner.measurements.handles
                finally:
                    done.set()
                    await polling
    asyncio.run(scenario())
