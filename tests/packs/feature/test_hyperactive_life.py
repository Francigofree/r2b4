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
                    "local_pose_continuous": True}}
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


async def configure(owner, *, stale=False):
    owner.measurements = Measurements(stale=stale)
    for name in ("hyperactive_life", "measure_sensors", "room_cruise"):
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
                run = await sdk.skill.run("hyperactive_life", duration_s=1.6,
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
            run = await sdk.skill.run("hyperactive_life", duration_s=.2, activity_s=.1, announce=False)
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
            run = await sdk.skill.run("hyperactive_life", activity_s=10, announce=False)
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
            run = await sdk.skill.run("hyperactive_life", duration_s=1,
                activity_s=.1, exercise_motion=False, announce=False)
            await eventually(lambda: not owner.skills.active)
            result = await sdk.skill.status(run["run_id"])
            assert result["state"] == "FAILED" and "EPOCH_CHANGED" in result["error"]
            assert not backend.calls and not owner.measurements.handles
    asyncio.run(scenario())


def test_missing_required_voice_fails_before_preparing_motion(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            run = await sdk.skill.run("hyperactive_life", duration_s=.2, activity_s=.1)
            await eventually(lambda: not owner.skills.active)
            result = await sdk.skill.status(run["run_id"])
            assert result["state"] == "FAILED" and "VOICE_SERVICE_UNAVAILABLE" in result["error"]
            assert not backend.calls and not owner.measurements.handles
            assert not owner.brain.history()
    asyncio.run(scenario())


def test_missing_localization_observes_then_uses_fresh_owner_readiness(tmp_path):
    async def scenario():
        async with robot_service(tmp_path, backend_factory=LifeBackend) as (owner, backend, sdk):
            await configure(owner)
            backend.bad_status = "localization"
            run = await sdk.skill.run("hyperactive_life", duration_s=2,
                activity_s=.1, announce=False)
            await eventually(lambda: any(e.kind == "LIFE_READINESS_WAIT" for e in owner.brain.history()))
            assert not backend.calls
            assert "autonomous_started_ns" not in owner.brain.snapshot()["primary_goal"]["life"]
            backend.bad_status = None
            await eventually(lambda: backend.active)
            await sdk.skill.stop(run["run_id"])
            assert not backend.active
    asyncio.run(scenario())
