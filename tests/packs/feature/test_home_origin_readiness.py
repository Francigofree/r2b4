"""HOME readiness consumes native status after the bounded origin STOP wait."""
import asyncio
import json
import time

import pytest

from tests.packs.feature.test_home_life import HomeBackend, setup_home
from tests.packs.feature.test_hyperactive_life import poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_skill_audio import audio_stack


@pytest.mark.parametrize("late_status", [None, "generation", "runtime", "fault"])
def test_home_ready_uses_post_origin_status_and_preserves_generation(tmp_path, monkeypatch, late_status):
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
                await setup_home(owner, backend)
                backend.empty_scene = True
                stop_wait = []
                after_origin = []
                execute = backend.execute
                def delayed_canonical_stop(action, **parameters):
                    result = execute(action, **parameters)
                    goal = owner.brain.snapshot()["primary_goal"]
                    life = (goal or {}).get("life") or {}
                    if (action == "v3.command.stop" and life.get("sensor_evidence")
                            and life.get("autonomous_started_ns") is None and not stop_wait):
                        stop_wait.append(time.monotonic_ns())
                        time.sleep(.65)  # Longer than the unchanged native status freshness bound.
                        stop_wait.append(time.monotonic_ns())
                    return result
                monkeypatch.setattr(backend, "execute", delayed_canonical_stop)
                qualify = owner.spatial.qualify_run_origin
                def qualify_original_origin(origin):
                    context = qualify(origin)
                    after_origin.append(origin)
                    return context
                monkeypatch.setattr(owner.spatial, "qualify_run_origin", qualify_original_origin)
                read = backend.read
                def post_origin_status(resource):
                    result = read(resource)
                    if resource == "operator.status" and after_origin and late_status == "runtime":
                        result["runtime_pid"] = 456
                    if resource == "v3.status" and after_origin:
                        if late_status == "generation":
                            result["estimate"]["localization_quality"]["generation"] = 2
                        elif late_status == "fault":
                            result.update(fault_layer="PICO", safety_decision="FAULT")
                    return result
                monkeypatch.setattr(backend, "read", post_origin_status)
                done = asyncio.Event()
                polling = asyncio.create_task(poll(owner, done))
                try:
                    run = await sdk.skill.run("home_life", return_to_start=False, duration_s=.5, activity_s=10, announce=False)
                    await eventually(lambda: not owner.skills.active, timeout=7)
                    result = await sdk.skill.status(run["run_id"])
                    events = [event.to_jsonable() for event in owner.brain.history()]
                    assert len(stop_wait) == 2 and stop_wait[1]-stop_wait[0] >= 650_000_000
                    assert len(after_origin) == 1
                    origin = after_origin[0]
                    assert origin.measurement_time_ns >= stop_wait[1]
                    if late_status is None:
                        assert result["state"] == "SUCCEEDED", result
                        ready = next(event for event in events if event["kind"] == "LIFE_READY")
                        assert ready["origin"] == origin.to_jsonable()
                        assert ready["measurement_time_ns"]-origin.measurement_time_ns < 500_000_000
                        assert ready["life"]["runtime_generation"] == origin.localization_generation == 1
                    else:
                        reason = {"generation": "LIFE_RUNTIME_GENERATION_CHANGED",
                                  "runtime": "HOME_ORIGIN_RUNTIME_CHANGED", "fault": "LIFE_RUNTIME_FAULT"}[late_status]
                        assert result["state"] == "FAILED" and reason in result["error"], result
                        assert not any(event["kind"] in {"LIFE_READY", "HOME_ORIGIN_CAPTURED"} for event in events)
                        assert not any(action.startswith("v3.command.") for action, _ in backend.calls)
                finally:
                    done.set()
                    await polling
        records = [json.loads(line) for line in (tmp_path/"runtime/public_world/events.ndjson").read_text().splitlines()]
        ready_input = next(row for row in records if row["kind"] == "life_input"
                           and row["value"]["action"] == "brain.life.ready")
        origin_input = next(row for row in records if row["kind"] == "home_origin")
        stamp = ready_input["value"]["status"]["monotonic_ns"]
        assert stamp >= origin_input["value"]["origin"]["measurement_time_ns"]
        assert 0 <= ready_input["publication_time_ns"]-stamp < 500_000_000
        assert ready_input["event_sequence"] > origin_input["event_sequence"]
        if late_status == "generation":
            assert ready_input["value"]["status"]["estimate"]["localization_quality"]["generation"] == 2
        elif late_status == "fault":
            assert ready_input["value"]["status"]["fault_layer"] == "PICO"
    asyncio.run(scenario())
