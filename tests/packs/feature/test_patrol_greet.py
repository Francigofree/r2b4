"""Conditional skill outcomes; real motion/worker integration is exercised by sim."""
import asyncio
from contextlib import asynccontextmanager
from copy import deepcopy
from types import SimpleNamespace
import time

import pytest

from robot_skills import greet, patrol_greet
from r2b4_perception.person_protocol import compact_person_snapshot


def person_state(*, present=True, generation="tracker", image_age_s=0):
    now = time.monotonic_ns()
    return {"schema": "R2B4_PERSON_STATE_V1", "running": True, "error": None,
        "observed_monotonic_ns": now, "frame_id": "R2B4_ODOM_LOCAL",
        "tracker_generation": generation, "vision_generation": "vision",
        "odometry_epoch": {"bridge_generation": 1, "source_session_id": 2,
                           "source_pid": 3, "odom_generation": 4},
        "robot_pose": {"x_m": 0., "y_m": 0., "yaw_rad": 0., "measurement_ns": now},
        "processed_image": {"measurement_ns": now - int(image_age_s * 1e9),
                            "person_count": int(present)},
        "tracks": [{"track_id": "person-1:" + generation, "estimate_status": "OBSERVED",
            "measurement_monotonic_ns": now, "prediction_valid_until_ns": now + 250_000_000,
            "confidence": .9, "x_m": 1.7, "y_m": 0.}] if present else []}


class Robot:
    def __init__(self, mode="person", *, block=None, failure=None):
        self.skill = self
        self.mode, self.block, self.failure = mode, block, failure
        self.calls = []
        self.state = {}
        self.observers = 1  # An unrelated consumer must survive.
        self.entered = asyncio.Event()
        self.ids = 0
        self.started = time.monotonic_ns()
        self.frozen_stamp = None

    @asynccontextmanager
    async def observe(self, **parameters):
        self.observers += 1
        try:
            yield self
        finally:
            self.observers -= 1

    async def call(self, action, **parameters):
        self.calls.append((action, parameters))
        return {}

    async def status(self):
        return {"measurement_state": "STALE" if self.mode == "gap" else "FRESH",
                "last_measurement_monotonic_ns": time.monotonic_ns(),
                "measurement_max_age_ns": 500_000_000, "person_present": self.mode != "absent"}

    async def person_state(self):
        return await self.read("person.state")

    async def close_person_state(self):
        self.calls.append(("person.close", {}))

    async def read(self, resource):
        if resource == "behavior.state":
            return self.state
        if resource == "v3.status":
            assert not self.state or self.state["lifecycle"] not in {"ACTIVE", "STARTING"}
            return {"monotonic_ns": time.monotonic_ns(), "mission": {"mode": "STOP"},
                    "enabled": False, "left_output": 0, "right_output": 0, "safety_decision": "STOP"}
        assert resource == "person.state"
        following = any(name == "follow_person" for name, _ in self.calls)
        state = person_state(present=self.mode != "absent", image_age_s=2 if self.mode == "gap" else 0,
                            generation="replacement" if following and self.mode == "epoch_loss" else "tracker")
        if self.mode in {"low_fps", "frozen"}:
            now = time.monotonic_ns()
            if self.mode == "low_fps":
                stamp = self.started + ((now-self.started)//333_333_333)*333_333_333
                state["tracks"][0]["estimate_status"] = "OBSERVED" if now-stamp < 110_000_000 else "PREDICTED"
            else:
                if self.frozen_stamp is None:
                    self.frozen_stamp = now
                stamp = self.frozen_stamp
            state["processed_image"]["measurement_ns"] = stamp
            state["tracks"][0].update(measurement_monotonic_ns=stamp,
                prediction_valid_until_ns=stamp+2_000_000_000)
        return state

    async def invoke(self, name, **parameters):
        self.calls.append((name, parameters))
        if name == "greet":
            assert self.state["lifecycle"] == "CANCELLED"
            if self.block == name:
                self.entered.set()
                await asyncio.Event().wait()
            if self.failure == name:
                raise RuntimeError("AUDIO_FAILED")
            return {"status": "SIMULATED", "delivery": "simulated_audio"}
        self.ids += 1
        state = self.state = {"name": name, "lifecycle": "ACTIVE", "behavior_id": str(self.ids),
            "mission_id": "mission-" + str(self.ids), "execution_started_ns": time.monotonic_ns()}
        if self.block == name:
            self.entered.set()
        try:
            if self.failure == name:
                raise RuntimeError("RUNTIME_FAULT")
            await asyncio.sleep(parameters["duration_s"])
            state["lifecycle"] = "COMPLETED"
            return {"status": "COMPLETED", **state}
        finally:
            if state["lifecycle"] == "ACTIVE":
                state["lifecycle"] = "CANCELLED"
                state["reason"] = name.upper() + "_SKILL_EXIT"
                if self.mode == "failed_during_cancel":
                    state.update(lifecycle="FAILED", reason="RUNTIME_FAULT")
                self.calls.append(("cancel:" + name, {}))


def run(robot):
    return patrol_greet.run(robot, duration_s=.9, check_interval_s=.5,
        approach_timeout_s=2, target_lost_timeout_s=.5, capture=False)


def test_old_observer_api_fails_before_any_motion():
    robot = Robot()
    async def old_status():
        return {"measurement_state": "FRESH", "last_measurement_monotonic_ns": time.monotonic_ns()}
    robot.status = old_status
    with pytest.raises(RuntimeError, match="PATROL_OBSERVER_API_MISMATCH"):
        asyncio.run(run(robot))
    assert robot.calls == [] and robot.observers == 1


def test_periodic_camera_check_waits_for_fresh_result_without_accepting_stale_presence():
    async def scenario():
        robot = Robot()
        pages = ["STALE", "FRESH"]
        async def status():
            return {"measurement_state": pages.pop(0), "person_present": True,
                    "measurement_max_age_ns": 250_000_000,
                    "last_measurement_monotonic_ns": time.monotonic_ns()}
        robot.status = status
        assert await patrol_greet._check_camera(robot, wait_s=.2) == "PERSON"
        assert pages == []
        assert patrol_greet._camera_presence({"measurement_state": "FRESH", "person_present": True,
            "measurement_max_age_ns": 250_000_000,
            "last_measurement_monotonic_ns": time.monotonic_ns()-1_000_000_000}) == "GAP"
    asyncio.run(scenario())


def test_conditional_encounter_stops_binds_greets_once_and_resumes_remaining_patrol():
    robot = Robot()
    result = asyncio.run(run(robot))
    names = [name for name, _ in robot.calls]
    assert names == ["room_cruise", "cancel:room_cruise", "motion.release", "motion.prepare", "follow_person",
                     "cancel:follow_person", "greet", "person.close", "motion.release", "room_cruise"]
    bound = next(params for name, params in robot.calls if name == "follow_person")
    assert bound["target_track_id"] == "person-1:tracker"
    assert [row["phase"] for row in result["phases"]] == ["PATROL", "APPROACH", "GREET", "RESUME"]
    assert result["phases"][1]["outcome"] == "REACHED"
    assert result["active_patrol_s"] == pytest.approx(.9)
    assert result["phases"][0]["mission_id"] != result["phases"][-1]["mission_id"]
    assert robot.observers == 1


@pytest.mark.parametrize("mode,check", [("absent", "ABSENT"), ("gap", "GAP")])
def test_empty_fresh_measurement_and_missing_data_are_distinct_and_neither_greets(mode, check):
    robot = Robot(mode)
    result = asyncio.run(run(robot))
    assert result["checks"] == {check: 1}
    assert not result["encounter_attempted"] and result["greeting"] is None
    assert [name for name, _ in robot.calls] == ["room_cruise"]
    assert robot.observers == 1


def test_changed_target_epoch_abandons_encounter_without_greeting_or_retargeting():
    robot = Robot("epoch_loss")
    result = asyncio.run(run(robot))
    assert result["phases"][1]["outcome"] == "TARGET_LOST"
    assert result["greeting"] is None
    assert [name for name, _ in robot.calls].count("follow_person") == 1
    assert result["phases"][-1]["phase"] == "RESUME" and robot.observers == 1


def test_host_failure_between_last_child_poll_and_cancel_never_starts_approach():
    robot = Robot("failed_during_cancel")
    with pytest.raises(RuntimeError, match="PATROL_PHASE_FAILED:RUNTIME_FAULT"):
        asyncio.run(run(robot))
    assert not any(name == "follow_person" for name, _ in robot.calls)
    assert robot.observers == 1


def test_arrival_uses_new_low_rate_measurements_despite_intermediate_prediction():
    robot = Robot("low_fps")
    result = asyncio.run(run(robot))
    assert result["greeting"]["status"] == "SIMULATED"
    assert result["phases"][1]["outcome"] == "REACHED"


def test_repeated_original_measurement_cannot_accrue_arrival_or_renew_target_liveness():
    robot = Robot("frozen")
    result = asyncio.run(run(robot))
    assert result["greeting"] is None
    assert result["phases"][1]["outcome"] in {"TARGET_UNAVAILABLE", "TARGET_LOST"}


@pytest.mark.parametrize("phase", ["room_cruise", "follow_person", "greet"])
def test_cancel_in_any_phase_releases_own_work_and_never_resumes(phase):
    async def scenario():
        robot = Robot(block=phase)
        task = asyncio.create_task(run(robot))
        await asyncio.wait_for(robot.entered.wait(), 4)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        calls = deepcopy(robot.calls)
        await asyncio.sleep(.15)
        assert robot.calls == calls and robot.observers == 1
        assert [name for name, _ in calls].count("room_cruise") == 1
        assert robot.state["lifecycle"] == "CANCELLED"
    asyncio.run(scenario())


@pytest.mark.parametrize("phase", ["room_cruise", "follow_person", "greet"])
def test_failure_never_automatically_resumes(phase):
    robot = Robot(failure=phase)
    with pytest.raises(RuntimeError, match="AUDIO_FAILED|RUNTIME_FAULT"):
        asyncio.run(run(robot))
    assert [name for name, _ in robot.calls].count("room_cruise") == 1
    assert robot.observers == 1


def test_person_protocol_keeps_original_empty_image_measurement():
    state = person_state(present=False)
    snapshot = compact_person_snapshot(SimpleNamespace(snapshot=lambda: state), time.monotonic_ns())
    assert snapshot["processed_image"] == state["processed_image"]
    assert patrol_greet._observation(snapshot) == ("ABSENT", None)


@pytest.mark.parametrize("change", ["predicted", "old_pose", "old_track", "changed_vision"])
def test_greeting_requires_original_fresh_target_and_pose(change):
    state = person_state()
    _, selected = patrol_greet._observation(state)
    if change == "predicted":
        state["tracks"][0]["estimate_status"] = "PREDICTED"
    elif change == "old_pose":
        state["robot_pose"]["measurement_ns"] -= 1_000_000_000
    elif change == "old_track":
        state["tracks"][0]["measurement_monotonic_ns"] -= 1_000_000_000
    else:
        state["vision_generation"] = "replacement"
    assert patrol_greet._observation(state, selected["target"])[1] is None


def test_parent_cancel_racing_child_cleanup_is_not_swallowed():
    async def scenario():
        entered = asyncio.Event()
        async def child():
            try:
                await asyncio.Event().wait()
            finally:
                entered.set()
                await asyncio.Event().wait()
        task = asyncio.create_task(child())
        await asyncio.sleep(0)
        parent = asyncio.create_task(patrol_greet._cancel(task))
        await entered.wait()
        parent.cancel()
        with pytest.raises(asyncio.CancelledError):
            await parent
    asyncio.run(scenario())


@pytest.mark.parametrize("moving", [False, True])
def test_greeting_uses_existing_audio_output_only_after_fresh_stop(monkeypatch, moving):
    from r2b4_orchestration import executor
    played = []
    monkeypatch.setattr(executor, "speak_text", lambda text, **kw: played.append((text, kw)))
    async def read(resource):
        return {"monotonic_ns": time.monotonic_ns(), "mission": {"mode": "STOP"},
            "safety_decision": "STOP", "enabled": moving, "left_output": 0, "right_output": 0}
    robot = SimpleNamespace(root="test-root", read=read)
    if moving:
        with pytest.raises(RuntimeError, match="GREETING_REQUIRES_FRESH_STOP"):
            asyncio.run(greet.run(robot))
        assert not played
    else:
        result = asyncio.run(greet.run(robot))
        assert result["status"] == "PLAYED" and played == [(result["text"], {"project_root": "test-root"})]
