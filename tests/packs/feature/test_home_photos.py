"""HOME photos retain camera lineage without delaying the production worker."""
import asyncio
import json
from pathlib import Path
import time

import pytest

from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually


ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize("problem", [None, "camera_failure", "blocked_camera", "blocked_metadata", "external_stop"])
def test_home_photos_keep_lineage_and_never_join_blocked_io_at_worker_exit(tmp_path, problem):
    # The patch executes inside the real skill worker, not the test process.
    # Its deliberately stuck media/filesystem calls must never delay STOP,
    # result delivery, worker exit, or the next invocation.
    source = '''import asyncio
import threading
import time
from pathlib import Path
from r2b4_orchestration import home_photos
from r2b4_perception import camera_media

async def run(robot, problem=None):
    home_photos.HOME_PHOTO_DIRECTORY = robot.root / "Pic" / "home"
    entered = threading.Event()
    metadata = {"source_sequence": 17, "measurement_monotonic_ns": 1000,
                "completed_monotonic_ns": 2000, "owner_generation": "camera-original",
                "calibration_id": "calibrated-original", "width": 640, "height": 480}
    def capture(output, *, root, stream, timeout_s, cancel_event):
        assert stream == "main" and timeout_s == 2
        entered.set()
        if problem in {"blocked_camera", "external_stop"}:
            time.sleep(120)
        if problem == "camera_failure":
            raise RuntimeError("original owner failure")
        path = Path(output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"jpeg-original")
        return {"output": str(path), "bytes": 13, **metadata}
    camera_media.capture_photo = capture
    writer_entered = threading.Event()
    if problem == "blocked_metadata":
        def blocked_write(*args):
            writer_entered.set()
            time.sleep(120)
        home_photos._write_sidecar = blocked_write
    photos = home_photos.HomeVisitPhotos(robot, robot.invocation_id)
    choice = {"type": "home_object_inspection", "skill": "observe_objects",
              "activity_id": "object-activity-original", "target": "object:chair-1:tracker",
              "target_evidence": {"label": "Dining Chair (bal)", "image_measurement_ns": 900}}
    photos.request(choice)
    for _ in range(100):
        if entered.is_set(): break
        await asyncio.sleep(.01)
    assert entered.is_set()
    if problem == "external_stop":
        (robot.root / "photo-entered").write_text("ready")
        await asyncio.sleep(120)
    if problem == "blocked_camera":
        photos.request(choice)
    else:
        await photos.task
        for _ in range(100):
            if problem == "blocked_metadata" and writer_entered.is_set(): break
            if problem != "blocked_metadata" and not photos.writer.is_alive(): break
            await asyncio.sleep(.01)
        if problem == "blocked_metadata":
            photos.request(choice)
    await robot.call("behavior.cancel", reason="PHOTO_TEST_PHASE_FINISHED")
    photos.close()
    await asyncio.sleep(0)
    if problem == "blocked_camera":
        try:
            await robot.call("camera.photo", output=str(robot.root / "extra.jpg"))
        except RuntimeError as exc:
            assert str(exc) == "CAMERA_PHOTO_BUSY"
        else:
            raise AssertionError("cancelled blocked camera admitted another I/O thread")
    return photos.snapshot()
'''

    async def scenario():
        async with robot_service(tmp_path) as (owner, backend, sdk):
            owner.skill_library.create("take_photo", (ROOT / "robot_skills/take_photo.py").read_text())
            await sdk.skill.create("photo_task", source)
            started = time.monotonic()
            run = await sdk.skill.run("photo_task", problem=problem)
            if problem == "external_stop":
                await eventually(lambda: (tmp_path / "photo-entered").exists(), timeout=2)
                await sdk.skill.stop(run["run_id"])
            await eventually(lambda: not owner.skills.active, timeout=3)
            result = await sdk.skill.status(run["run_id"])
            assert result["state"] == ("CANCELLED" if problem == "external_stop" else "SUCCEEDED"), result
            assert time.monotonic() - started < 3
            assert backend.stop_seen.is_set() and not backend.active
            if problem == "external_stop":
                assert result["returncode"] == 0, result  # No grace-period SIGKILL.
                return
            receipt = result["result"]
            assert receipt["dropped"] == int(problem in {"blocked_camera", "blocked_metadata"})
            row, = receipt["attempts"]
            expected = "FAILED" if problem == "camera_failure" else "CANCELLED" if problem == "blocked_camera" else "SAVED"
            assert row["status"] == expected
            output = Path(row["output"])
            assert output.is_relative_to(tmp_path / "Pic/home")
            assert "dining-chair-bal_inspect_object-chair-1-tracker_" in output.name
            if problem in {None, "camera_failure"}:
                evidence = json.loads(output.with_suffix(".json").read_text())
                assert evidence["activity_id"] == "object-activity-original"
                assert evidence["target_context"]["image_measurement_ns"] == 900
                assert evidence["target_presence_verified_by_photo"] is False
                if problem is None:
                    assert output.read_bytes() == b"jpeg-original"
                    assert evidence["camera"]["source_sequence"] == 17
                    assert evidence["camera"]["measurement_monotonic_ns"] == 1000
                    assert evidence["camera"]["owner_generation"] == "camera-original"
                    assert row["sidecar_status"] == "SAVED"
                else:
                    assert "original owner failure" in evidence["result"]["error"]
            if problem == "blocked_metadata":
                assert row["sidecar_status"] == "PENDING"
            # A completed worker cannot hold the next invocation behind I/O.
            await sdk.skill.create("after_photo", "async def run(robot): return 'ready'")
            next_run = await sdk.skill.run("after_photo")
            await eventually(lambda: not owner.skills.active)
            assert (await sdk.skill.status(next_run["run_id"]))["result"] == "ready"
    asyncio.run(scenario())


def test_home_photo_dependencies_are_published_in_repository_catalog():
    from r2b4_orchestration.skill_library import SkillLibrary
    library = SkillLibrary(ROOT / "robot_skills")
    for name in ("home_life", "visit_object"):
        descriptor = library.load(name).descriptor
        assert "take_photo" in descriptor["uses"]
        assert "camera.photo" in descriptor["capabilities"]


def test_finite_home_visit_photographs_approach_and_inspection_without_extra_motion(tmp_path):
    from tests.packs.feature.test_home_life import HomeBackend, setup_home
    from tests.packs.feature.test_hyperactive_life import poll

    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            # Redirect just the filesystem/camera boundary inside the worker.
            # The HOME recipe, policy, activity dispatch and photo helper run
            # unchanged against the controlled canonical navigation owner.
            redirect = ('from pathlib import Path\nfrom r2b4_orchestration import home_photos\n'
                        'home_photos.HOME_PHOTO_DIRECTORY = Path(__file__).parent.parent / "Pic/home"\n')
            owner.skill_library.update("visit_object", redirect + (ROOT / "robot_skills/visit_object.py").read_text())
            owner.skill_library.create("take_photo", '''from pathlib import Path
async def run(robot, output, stream, timeout_s):
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"original-camera-jpeg")
    return {"output": output, "source_sequence": 23, "measurement_monotonic_ns": 1000,
            "owner_generation": "original-camera", "calibration_id": "original-calibration"}
''')
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run("visit_object", entity_id="object:chair-1:tracker", timeout_s=6, announce=False)
                await eventually(lambda: not owner.skills.active, timeout=9)
                result = await sdk.skill.status(run["run_id"])
                assert result["state"] == "SUCCEEDED", result
                assert result["result"]["visits_completed"] == 1
                rows = result["result"]["photos"]["attempts"]
                assert [row["phase"] for row in rows] == ["approach", "inspect"], rows
                assert all(row["status"] == "SAVED" for row in rows)
                for row in rows:
                    photo = Path(row["output"])
                    assert photo.is_relative_to(tmp_path / "Pic/home")
                    assert photo.read_bytes() == b"original-camera-jpeg"
                    evidence = json.loads(photo.with_suffix(".json").read_text())
                    assert evidence["target"] == "object:chair-1:tracker"
                    assert evidence["camera"]["source_sequence"] == 23
                assert sum(action == "v3.command.navigate" for action, _ in backend.calls) == 1
                assert not backend.active and not owner.object_observation._sessions
            finally:
                done.set()
                await polling
    asyncio.run(scenario())
