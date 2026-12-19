"""Saved perception validation crosses the SDK, host and actual vision-session owner."""
import asyncio
from pathlib import Path
import threading
import time

import pytest

from test_native_peripheral_lifecycle import service, eventually
from test_sdk_measurements import host
from test_robot_skill_sdk import finished
from test_skill_observation import DetectorOwner
from r2b4_orchestration.skill_observation import SkillObservationAdapter
from r2b4_orchestration.vision_client import VisionClient
from r2b4_perception.vision_media_socket import VisionMediaServer
from robot_skills.validate_perception import _progress


@pytest.mark.parametrize("blocked_journal", [False, True])
def test_saved_perception_keeps_external_observer_and_empty_original_frames(service, blocked_journal):
    root, pipe, server = service
    detector = DetectorOwner()
    vision = VisionMediaServer(detector, root / "vision.sock")
    vision.start()
    stop = threading.Event()
    journal_entered, journal_release = threading.Event(), threading.Event()
    def publish():
        while not stop.wait(.03):
            detector.publish()  # A fresh empty detection is still a measurement.
    thread = threading.Thread(target=publish)
    thread.start()
    async def scenario():
        async with host(root) as (runtime, backend, sdk, adapter):
            if blocked_journal:
                original = runtime._evidence
                def blocked(record):
                    journal_entered.set()
                    assert journal_release.wait(5)
                    original(record)
                runtime._evidence = blocked
            runtime.skill_observation.close()
            runtime.skill_observation = SkillObservationAdapter(root,
                client=VisionClient(root / "vision.sock"), environment="offline")
            for name in ("system_validation", "validate_perception"):
                source = (Path(__file__).resolve().parents[3] / "robot_skills" / (name + ".py")).read_text()
                await sdk.skill.create(name, source)
            async with sdk.observe() as external:
                initial = await external.status()
                started = await sdk.skill.run("system_validation", components=["perception"])
                terminal = await finished(runtime, sdk, started["run_id"])
                assert terminal["state"] == "SUCCEEDED" and not terminal.get("callback_error"), terminal
                component = terminal["result"]["components"][0]
                assert component["binding"]["invocation_id"] == started["run_id"]
                cases = {r["check"]: r["verdict"] for r in component["cases"]}
                assert cases == {"perception.original_frame_progress": "PASS", "perception.own_release": "PASS",
                    "perception.consumer_isolation": "PASS", "perception.calibrated_pixels": "INCONCLUSIVE",
                    "perception.target_loss_epoch": "INCONCLUSIVE"}, component
                current = await external.status()
                assert current["owner_generation"] == initial["owner_generation"]
                assert current["source_frame_sequence"] > initial["source_frame_sequence"]
                assert len(detector.demands) == 1 and not backend.calls
                if blocked_journal:
                    assert journal_entered.is_set() and not journal_release.is_set()
                    # The next real worker and its cleanup also finish while
                    # artifact I/O remains blocked in the passive writer.
                    next_run = await sdk.skill.run("validate_perception")
                    next_terminal = await finished(runtime, sdk, next_run["run_id"])
                    assert next_terminal["state"] == "SUCCEEDED" and not next_terminal.get("callback_error")
                    assert len(detector.demands) == 1
                    for index in range(300):
                        runtime._queue_evidence("injected_overflow", index)
                    assert (await sdk.read("evidence.status"))["integrity"] == "INCOMPLETE"
            await asyncio.to_thread(eventually, lambda: not detector.demands)
    try:
        asyncio.run(scenario())
        assert not pipe.drive.writes and server.motion_client is None
    finally:
        journal_release.set()
        stop.set()
        thread.join(2)
        vision.stop()


@pytest.mark.parametrize("fault", ["cached_frame", "stale", "new_generation"])
def test_detection_completion_or_sequence_does_not_replace_original_frame(fault):
    baseline = dict(owner_generation="original", status="READY", clock_domain="host_monotonic",
        measurement_state="FRESH", source_sequence=1, source_frame_sequence=3,
        last_measurement_monotonic_ns=10, completed_monotonic_ns=11, monotonic_ns=12, geometry_state="VALID")
    changed = {**baseline, "source_sequence": 2, "source_frame_sequence": 4,
               "last_measurement_monotonic_ns": 20, "completed_monotonic_ns": 21, "monotonic_ns": 22}
    changed.update({"cached_frame": {"source_frame_sequence": 3}, "stale": {"measurement_state": "STALE"},
                    "new_generation": {"owner_generation": "replacement"}}[fault])
    class Observer:
        async def status(self):
            return changed
    with pytest.raises(ValueError if fault == "new_generation" else TimeoutError):
        asyncio.run(_progress(Observer(), baseline, .01))


def test_production_observer_exposes_empty_frame_lineage_and_staleness():
    from r2b4_perception.skill_observation import PersonObserver
    detector = DetectorOwner()
    observer = PersonObserver(detector)
    try:
        first = observer.page()
        assert first["measurement_state"] == "FRESH" and first["source_frame_sequence"] == 2
        assert first["source_sequence"] == 1 and first["events"] == []
        # A newly completed result from an old physical frame remains stale.
        detector.publish(measured=time.monotonic_ns() - detector.maximum_age_ns - 1)
        eventually(lambda: observer.page()["measurement_state"] == "STALE")
        assert observer.page()["completed_monotonic_ns"] > observer.page()["last_measurement_monotonic_ns"]
    finally:
        observer.close()
