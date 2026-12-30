"""S1 production SDK/worker/Brain path with controlled canonical device owners."""
import asyncio
import json
from pathlib import Path
import time

import pytest

from tests.packs.feature.test_robot_skill_sdk import FakeCanonicalOwner, robot_service, eventually
from tools.golden_life import evaluate, replay_policy

ROOT = Path(__file__).resolve().parents[3]


class LifeBackend(FakeCanonicalOwner):
    reads = FakeCanonicalOwner.reads | {"motion.session"}
    actions = FakeCanonicalOwner.actions | {"motion.prepare"}
    capability_names = frozenset(reads | actions)

    def __init__(self, root):
        super().__init__(root)
        self.bad_status = None

    def read(self, resource):
        if resource == "motion.session":
            return {"running": True, "recording": {"mode": "full", "hz": 5}}
        result = super().read(resource)
        if resource == "v3.status":
            result["safety_reason"] = "ALLOW" if self.active else "NOT_ACTIVE"
            result["estimate"] = {"frame_id": "R2B4_BOOT_ROBOT_MAP",
                "local_pose": {"frame_id": "R2B4_ODOM_LOCAL"}, "map_to_odom": {},
                "localization_quality": {"local_translation": "GOOD", "heading": "GOOD",
                    "global_position": "LOST" if self.bad_status == "localization" else "GOOD",
                    "local_pose_continuous": True, "generation": 1}}
            result.update(enabled=self.active, left_output=.1 if self.active else 0,
                          right_output=.1 if self.active else 0)
            if not self.active:
                result["mission"].update(mode="STOP", lifecycle="IDLE")
            if self.bad_status == "stale":
                result["monotonic_ns"] -= 2_000_000_000
            elif self.bad_status == "fault":
                result.update(fault_layer="PICO", safety_decision="FAULT")
        return result

    def execute(self, action, **parameters):
        if action == "motion.prepare":
            return self.read("motion.session")
        return super().execute(action, **parameters)


class Measurements:
    capability_names = {"measurements.open", "measurements.snapshot", "measurements.close"}

    def __init__(self, *, stale=False, change_epoch=False):
        self.handles = set()
        self.sequence = 0
        self.stale = stale
        self.change_epoch = change_epoch

    def call(self, action, params, *, invocation_id):
        if action == "measurements.open":
            self.handles.add(invocation_id)
            return {"handle": invocation_id}
        if action == "measurements.close":
            self.handles.discard(invocation_id)
            return {"closed": True}
        self.sequence += 1
        return {"schema": "R2B4_MEASUREMENTS_V1", "state": "AVAILABLE",
                "generation": "new-epoch" if self.change_epoch and self.sequence > 1 else "native-test-epoch",
                "config_id": "controlled-native-input-v1",
                "devices": [{"device_id": "lidar", "kind": "lidar_scan", "sequence": self.sequence,
                    "measurement_time_ns": time.monotonic_ns() - (2_000_000_000 if self.stale else 0),
                    "valid": True, "state": "FRESH"}]}

    def close_invocation(self, invocation):
        self.handles.discard(invocation)

    def close(self):
        self.handles.clear()


class HeldCruiseBackend(LifeBackend):
    """The first finite cruise starts, then receives fresh native zero velocity."""
    stop_problem = None
    hold_every_cruise = False

    def __init__(self, root):
        super().__init__(root)
        self.command_started = 0

    def execute(self, action, **parameters):
        result = super().execute(action, **parameters)
        if action == "v3.command.explore":
            self.command_started = time.monotonic()
        return result

    def read(self, resource):
        result = super().read(resource)
        if resource != "v3.status" or not self.calls:
            return result
        if self.active and (len(self.calls) == 1 or self.hold_every_cruise) and time.monotonic()-self.command_started > .08:
            result.update(safety_decision="STOP", safety_reason="ACTUATION_REVOKED",
                          enabled=False, left_output=0, right_output=0)
        elif not self.active and self.stop_problem:
            if self.stop_problem == "stale":
                result["monotonic_ns"] -= 2_000_000_000
            elif self.stop_problem == "epoch":
                result["estimate"]["localization_quality"]["generation"] = 2
            elif self.stop_problem == "output":
                result["left_output"] = .1
            elif self.stop_problem == "pending":
                result["mission"].update(mode="EXPLORE", lifecycle="ACTIVE")
            elif self.stop_problem == "fault":
                result.update(fault_layer="PICO", safety_decision="FAULT")
        return result


class AdmissionHeldCruiseBackend(HeldCruiseBackend):
    """The first accepted mission stays in a native planning HOLD until its deadline."""

    def read(self, resource):
        result = super().read(resource)
        if resource == "v3.status" and self.active and len(self.calls) == 1:
            result["navigation"].update(status="IDLE", reason="NAV2_PENDING")
        return result


async def configure(owner, *, stale=False):
    owner.measurements = Measurements(stale=stale)
    for name in ("hyperactive_life", "measure_sensors", "room_cruise", "observe_objects"):
        owner.skill_library.create(name, (ROOT / "robot_skills" / (name + ".py")).read_text())


async def poll(owner, done):
    while not done.is_set():
        await asyncio.to_thread(owner.poll_safely)
        await asyncio.sleep(.02)


@pytest.mark.parametrize("motion", [False, True])
def test_local_life_observes_outcomes_then_reselects_on_production_worker(tmp_path, motion):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=1.6,
                    activity_s=.15, exercise_motion=motion, announce=False)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                events = [event.to_jsonable() for event in owner.brain.history()]
                completed = [e for e in events if e["kind"] == "LIFE_ACTIVITY_COMPLETED"]
                assert completed and completed[0]["life"]["activity"]["type"] == "self_check"
                assert any(e["life"]["activity"]["type"] == ("exploration" if motion else "sensor_watch")
                           for e in completed)
                assert events[-1]["kind"] in {"LIFE_WINDOW_ENDED", "SKILL_RESULT", "GOAL_COMPLETED"}
                assert not backend.active and not owner.measurements.handles
                assert bool(backend.calls) == motion
                assert all(action == "v3.command.explore" for action, _ in backend.calls)
                assert owner.evidence_status()["dropped"] == 0
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    records = [json.loads(line) for line in (tmp_path / "runtime/public_world/events.ndjson").read_text().splitlines()]
    assert any(row["kind"] == "life_measurement" for row in records)
    assessment = evaluate(records)
    assert assessment["s1_scope"]["verdict"] == "PASS", assessment["s1_scope"]
    assert all(row["verdict"] == "NOT PROVEN" for row in assessment["criteria"].values())
    assert replay_policy(records)["verdict"] == "MATCH"
    # Earlier successful sensor chains cannot hide a later root failure.
    start = next(row for row in records if row["kind"] == "brain"
                 and row["value"]["kind"] == "LIFE_STARTED")
    def terminal_record(kind, offset=1):
        row = json.loads(json.dumps(start))
        row["event_sequence"] = max(r["event_sequence"] for r in records
                                    if r["producer_id"] == start["producer_id"]) + offset
        row["value"].update(kind=kind, reason="REQUESTED_EXECUTION_UNPROVEN")
        return row
    failed = records + [terminal_record("GOAL_FAILED")]
    assert evaluate(failed)["s1_scope"]["verdict"] == "FAIL"
    # An explicit window close never masks failure; an unrelated child failure
    # does not revoke the root. External cancellation needs window evidence.
    assert evaluate(records + [terminal_record("LIFE_WINDOW_ENDED"),
                              terminal_record("GOAL_FAILED", 2)])["s1_scope"]["verdict"] == "FAIL"
    child_failure = terminal_record("GOAL_FAILED")
    child_failure["value"]["goal_id"] = "other-child-goal"
    assert evaluate(records + [child_failure])["s1_scope"]["verdict"] == "PASS"
    without_window = [r for r in json.loads(json.dumps(records))
                      if r.get("value", {}).get("kind") != "LIFE_WINDOW_ENDED"]
    # Preserve journal continuity when testing revocation rather than evidence loss.
    for sequence, row in enumerate(without_window):
        row["event_sequence"] = sequence
    cancelled = terminal_record("GOAL_CANCELLED")
    cancelled["event_sequence"] = len(without_window)
    assert evaluate(without_window + [cancelled])["s1_scope"]["verdict"] == "NOT PROVEN"
    ended = terminal_record("LIFE_WINDOW_ENDED")
    ended["event_sequence"] = len(without_window)
    cancelled["event_sequence"] += 1
    assert evaluate(without_window + [ended, cancelled])["s1_scope"]["verdict"] == "PASS"
    changed_choice = json.loads(json.dumps(records))
    next(row for row in changed_choice if row["kind"] == "brain"
         and row["value"]["kind"] == "LIFE_ACTIVITY_SELECTED")["value"]["life"]["activity"]["skill"] = "other"
    assert replay_policy(changed_choice)["verdict"] == "MISMATCH"
    # Removing a source cannot be repaired by the Brain's own success claims.
    omitted = [row for row in records if row["kind"] != ("behavior" if motion else "life_measurement")]
    assert evaluate(omitted)["s1_scope"]["verdict"] == "NOT PROVEN"
    # A preserved source that contradicts a claimed outcome is an actual failure.
    altered = json.loads(json.dumps(records))
    witness = next(row for row in altered if row["kind"] == "life_measurement")
    witness["value"]["snapshot"]["devices"][0]["sequence"] += 1000
    assert evaluate(altered)["s1_scope"]["verdict"] != "PASS"


@pytest.mark.parametrize("bad", ["sensor", "stale", "fault"])
def test_invalid_original_data_or_runtime_fault_never_starts_exploration(tmp_path, bad):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner, stale=bad == "sensor")
            backend.bad_status = bad
            run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=.2, activity_s=.1, announce=False)
            await eventually(lambda: not owner.skills.active)
            result = await sdk.skill.status(run["run_id"])
            assert result["state"] == "FAILED", result
            assert not backend.calls and not backend.active and not owner.measurements.handles
            assert not any(e.kind == "LIFE_ACTIVITY_COMPLETED" for e in owner.brain.history())
    asyncio.run(scenario())


def test_stop_revokes_life_and_late_choice_cannot_start_new_motion(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            run = await sdk.skill.run("hyperactive_life", observe_environment=False, activity_s=10, announce=False)
            await eventually(lambda: backend.active)
            await sdk.stop()
            await eventually(lambda: not owner.skills.active)
            count = len(backend.calls)
            await asyncio.sleep(.2)
            assert not backend.active and len(backend.calls) == count
            assert not owner.measurements.handles
            assert (await sdk.skill.status(run["run_id"]))["state"] == "CANCELLED"
            with pytest.raises(RuntimeError, match="REVOKED"):
                await type(sdk)(sdk.socket_path, root=tmp_path, invocation_id=run["run_id"]).call("brain.life.next")
            assert owner.brain.snapshot()["primary_goal"]["lifecycle"] == "CANCELLED"
    asyncio.run(scenario())


def test_native_epoch_change_stops_life_without_automatic_recovery(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            owner.measurements.change_epoch = True
            run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=1,
                activity_s=.1, exercise_motion=False, announce=False)
            await eventually(lambda: not owner.skills.active)
            result = await sdk.skill.status(run["run_id"])
            assert result["state"] == "FAILED" and "EPOCH_CHANGED" in result["error"]
            assert not backend.calls and not owner.measurements.handles
    asyncio.run(scenario())


def test_missing_optional_voice_preserves_autonomous_motion_and_cleanup(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=.2, activity_s=.1)
            await eventually(lambda: not owner.skills.active)
            result = await sdk.skill.status(run["run_id"])
            assert result["state"] == "SUCCEEDED", result
            assert any(action == "v3.command.explore" for action, _ in backend.calls)
            assert not backend.active and not owner.measurements.handles
            assert any(event.kind == "LIFE_READY" for event in owner.brain.history())
    asyncio.run(scenario())


def test_missing_localization_observes_then_uses_fresh_owner_readiness(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            backend.bad_status = "localization"
            run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=2,
                activity_s=.1, announce=False)
            await eventually(lambda: any(e.kind == "LIFE_READINESS_WAIT" for e in owner.brain.history()))
            assert not backend.calls
            assert "autonomous_started_ns" not in owner.brain.snapshot()["primary_goal"]["life"]
            backend.bad_status = None
            await eventually(lambda: backend.active)
            await sdk.skill.stop(run["run_id"])
            assert not backend.active
    asyncio.run(scenario())


@pytest.mark.parametrize("never_started", [False, True])
def test_stopped_blocked_cruise_observes_new_sensors_then_selects_new_mission(tmp_path, never_started):
    async def scenario():
        factory = AdmissionHeldCruiseBackend if never_started else HeldCruiseBackend
        async with robot_service(tmp_path, backend_factory=factory) as (owner, backend, sdk):
            await configure(owner)
            if never_started:
                # Scale the admission window, preserving the real worker/host
                # lifecycle and original behavior deadline evidence.
                source = (ROOT / "robot_skills/room_cruise.py").read_text()
                owner.skill_library.update("room_cruise", source.replace("duration_s + 30", "duration_s + .3"))
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=2.4,
                    activity_s=.15, announce=False)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                events = [e.to_jsonable() for e in owner.brain.history()]
                blocked = next(e for e in events if e["kind"] == "LIFE_ACTIVITY_BLOCKED")
                later = [e for e in events if e["sequence"] > blocked["sequence"]]
                selected = [e for e in later if e["kind"] == "LIFE_ACTIVITY_SELECTED"]
                assert selected[0]["life"]["activity"]["skill"] == "measure_sensors"
                assert any(e["life"]["activity"]["skill"] == "room_cruise" for e in selected[1:])
                assert len(backend.calls) >= 2 and not backend.active
                assert not owner.measurements.handles
                if never_started:
                    assert blocked["life"]["activity"]["outcome"]["execution_started_ns"] is None
                # The original failed behavior remains failed, with its own identity.
                history = [e.to_jsonable() for e in owner.behaviors.history()]
                assert any(e["kind"] == "BEHAVIOR_FAILED" and e["reason"] == "REQUESTED_EXECUTION_UNPROVEN"
                           and e["behavior_id"] == blocked["life"]["activity"]["behavior_id"] for e in history)
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
    records = [json.loads(line) for line in (tmp_path / "runtime/public_world/events.ndjson").read_text().splitlines()]
    assessment = evaluate(records)
    assert assessment["s1_scope"]["verdict"] == "PASS", assessment
    assert len(assessment["s1_scope"]["verified_blocked_outcomes"]) == 1
    assert replay_policy(records)["verdict"] == "MATCH"
    # A host summary cannot replace the original STOP or failed-behavior source.
    for kind in ("life_input", "behavior"):
        changed = json.loads(json.dumps(records))
        for row in changed:
            value = row.get("value", {})
            if kind == "life_input" and row.get("kind") == kind and value.get("action") == "brain.life.blocked":
                value["status"]["left_output"] = .1
            if kind == "behavior" and row.get("kind") == kind and value.get("kind") == "BEHAVIOR_FAILED":
                value["reason"] = "RUNTIME_FAULT"
        assert evaluate(changed)["s1_scope"]["verdict"] != "PASS"


@pytest.mark.parametrize("problem", ["stale", "epoch", "output", "pending", "fault"])
def test_blocked_cruise_requires_new_valid_same_epoch_stop(tmp_path, problem):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HeldCruiseBackend) as (owner, backend, sdk):
            await configure(owner)
            backend.stop_problem = problem
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False, duration_s=2, activity_s=.15, announce=False)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "FAILED", result
                assert len(backend.calls) == 1 and not backend.active
                assert not any(e.kind == "LIFE_ACTIVITY_BLOCKED" for e in owner.brain.history())
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_repeated_blocked_cruise_has_bounded_recovery(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HeldCruiseBackend) as (owner, backend, sdk):
            await configure(owner)
            backend.hold_every_cruise = True
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False, activity_s=.15, announce=False)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "FAILED" and "RECOVERY_EXHAUSTED" in result["error"], result
                assert len(backend.calls) == 4 and not backend.active
                assert sum(e.kind == "LIFE_ACTIVITY_BLOCKED" for e in owner.brain.history()) == 3
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


@pytest.mark.parametrize("problem", ["fault", "epoch"])
def test_recovery_rechecks_owner_after_new_measurement_before_any_motion(tmp_path, problem):
    class RecoveryBackend(HeldCruiseBackend):
        generation = 1

        def read(self, resource):
            state = super().read(resource)
            if resource == "v3.status":
                state["estimate"]["localization_quality"]["generation"] = self.generation
            return state

    async def scenario():
        async with robot_service(tmp_path, backend_factory=RecoveryBackend) as (owner, backend, sdk):
            await configure(owner)

            class RecoveryMeasurements(Measurements):
                def call(self, action, params, *, invocation_id):
                    result = super().call(action, params, invocation_id=invocation_id)
                    blocks = [e.to_jsonable() for e in owner.brain.history() if e.kind == "LIFE_ACTIVITY_BLOCKED"]
                    if action == "measurements.snapshot" and blocks:
                        old_id = blocks[0]["life"]["activity"]["activity_id"]
                        # Replaying the same outcome during recovery cannot
                        # consume another attempt or duplicate experience.
                        with pytest.raises(RuntimeError, match="IDENTITY_MISMATCH"):
                            owner.brain.blocked_life_activity(invocation_id, old_id, backend.read("v3.status"))
                        if problem == "epoch":
                            backend.generation = 2
                        else:
                            backend.bad_status = "fault"
                    return result

            owner.measurements = RecoveryMeasurements()
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False, activity_s=.15, announce=False)
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "FAILED", result
                assert ("GENERATION_CHANGED" if problem == "epoch" else "RUNTIME_FAULT") in result["error"]
                assert len(backend.calls) == 1 and not backend.active
                episodes = owner.world.read("life:experience", "activities").value["episodes"]
                assert len(episodes) == 1 and episodes[0]["status"] == "BLOCKED"
                assert sum(e.kind == "LIFE_ACTIVITY_BLOCKED" for e in owner.brain.history()) == 1
            finally:
                done.set()
                await polling
    asyncio.run(scenario())


def test_stop_during_blocked_recovery_revokes_late_outcome_and_new_motion(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=HeldCruiseBackend) as (owner, backend, sdk):
            await configure(owner)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("hyperactive_life", observe_environment=False, activity_s=1, announce=False)
                await eventually(lambda: any(e.kind == "LIFE_ACTIVITY_BLOCKED" for e in owner.brain.history()))
                blocked = next(e.to_jsonable() for e in owner.brain.history() if e.kind == "LIFE_ACTIVITY_BLOCKED")
                await eventually(lambda: any(e.kind == "LIFE_ACTIVITY_SELECTED"
                    and e.sequence > blocked["sequence"]
                    and e.to_jsonable()["life"]["activity"]["skill"] == "measure_sensors"
                    for e in owner.brain.history()))
                await sdk.stop()
                await eventually(lambda: not owner.skills.active)
                await asyncio.sleep(.2)
                assert len(backend.calls) == 1 and not backend.active
                assert not owner.measurements.handles
                assert (await sdk.skill.status(run["run_id"]))["state"] == "CANCELLED"
                bound_sdk = type(sdk)(sdk.socket_path, root=tmp_path, invocation_id=run["run_id"])
                with pytest.raises(RuntimeError, match="REVOKED|ACTIVE_SKILL"):
                    await bound_sdk.call("brain.life.blocked",
                        activity_id=blocked["life"]["activity"]["activity_id"])
                await bound_sdk.close()
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
