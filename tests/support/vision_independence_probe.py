"""Motorless service-boundary probe, executed in a fresh V3-denied interpreter."""
from __future__ import annotations

import importlib.abc
import json
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from types import SimpleNamespace


class DenyV3(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == "v3" or fullname.startswith("v3.") or fullname.startswith("v3_"):
            raise AssertionError(f"independent vision attempted executor import: {fullname}")


def wait_for(predicate, timeout_s=4):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.01)
    raise AssertionError("service-boundary condition did not complete")


def run(project, output):
    sys.path.insert(0, str(project))
    sys.meta_path.insert(0, DenyV3())
    from r2b4_orchestration.vision_client import VisionClient
    from r2b4_orchestration.vision_contracts import CameraJpegMetadata
    from r2b4_orchestration.skill_observation import SkillObservationAdapter
    from r2b4_perception.vision_config import load_vision_config
    from r2b4_perception.vision_media_socket import VisionMediaServer
    from r2b4_perception.vision_owner import CameraVisionOwner
    from r2b4_perception.person_detection import NativePersonDetector, PersonBox, PersonDetection
    from r2b4_perception.picamera2_camera import CameraEdgeSnapshot, CameraFrameSnapshot, CameraRuntimeStatus
    from r2b4_er2.media import VisionMediaClient

    actual = load_vision_config(project)
    assert actual.camera_device is not None and actual.person_detection_backend is not None
    # The same active vision configuration must work without any motion files,
    # motion sections, encoder, IMU or LiDAR configuration.
    output.mkdir()
    conf = output / "conf"
    conf.mkdir()
    hardware = json.loads((project / "conf/hardver.json").read_text())
    control = json.loads((project / "conf/vezerles.json").read_text())
    (conf / "hardver.json").write_text(json.dumps({key: hardware[key] for key in ("camera", "person_detection")}))
    (conf / "vezerles.json").write_text(json.dumps({"sensor_policy": {
        "camera_maximum_frame_age_ns": control["sensor_policy"]["camera_maximum_frame_age_ns"]},
        "runtime_affinity": control["runtime_affinity"]}))
    assert load_vision_config(output) == actual
    encoder = shutil.which("ffmpeg")
    assert encoder, "installed clip capability requires ffmpeg"
    jpeg = subprocess.run([encoder, "-hide_banner", "-loglevel", "error", "-f", "lavfi", "-i",
        "color=c=black:s=32x32", "-frames:v", "1", "-threads", "1", "-c:v", "mjpeg",
        "-f", "image2pipe", "pipe:1"], check=True, capture_output=True).stdout
    K = ((24., 0., 16.), (0., 24., 16.), (0., 0., 1.))

    class Camera:
        owner_generation = "probe-camera-generation"
        running = False
        sequence = starts = stops = 0
        frame = None
        photo = SimpleNamespace(last_error=None, last_output=None, last_metadata=None)
        lock = threading.Lock()

        def start(self):
            self.running = True
            self.starts += 1
            return True

        def stop(self):
            self.running = False
            self.stops += 1

        def get_runtime_status(self):
            return CameraRuntimeStatus(self.running, self.sequence, 0, None, "imx708", 0)

        def get_edge_snapshot(self):
            with self.lock:
                return CameraEdgeSnapshot(self.get_runtime_status(), self.frame)

        def wait_for_new_frame(self, after_sequence, timeout_s):
            time.sleep(min(timeout_s, 0.02))
            with self.lock:
                if self.running:
                    self.sequence += 1
                    stamp = time.monotonic_ns()
                    self.frame = CameraFrameSnapshot(self.sequence, stamp, stamp, stamp, 0, 20_000_000,
                        32, 32, "RGB888", 96, 3072, "fixed", 1., bytes(3072), "CALIBRATED", "probe", K,
                        0, owner_generation=self.owner_generation)
                return CameraEdgeSnapshot(self.get_runtime_status(), self.frame)

        def request_jpeg(self, target, *, stream_name):
            with self.lock:
                frame = self.frame
                if frame is None:
                    return False
                stamp = time.monotonic_ns()
                metadata = CameraJpegMetadata(frame.sequence, frame.sensor_timestamp_ns,
                    frame.measurement_monotonic_ns, stamp, "probe", stream_name, 32, 32, K,
                    self.owner_generation)
                Path(target).write_bytes(jpeg)
                self.photo = SimpleNamespace(last_error=None, last_output=str(target), last_metadata=metadata)
                return True

        def get_photo_status(self):
            return self.photo

    class Backend:
        present = False

        def detect(self, frame):
            return (PersonDetection(.9, PersonBox(.2, .2, .4, .8)),) if self.present else ()

    camera, backend = Camera(), Backend()
    owner = CameraVisionOwner(lambda: camera,
        lambda source: NativePersonDetector(source, backend, camera_geometry_config=actual.camera_geometry),
        maximum_age_ns=actual.maximum_frame_age_ns, idle_grace_s=0.01)
    owner.project_root = output
    server = VisionMediaServer(owner, output / "vision.sock")
    server.start()
    client = VisionClient(output / "vision.sock", root=output, timeout_s=3)
    skills = SkillObservationAdapter(output, client=client)
    try:
        assert client.status()["camera_state"] == "OFF" and camera.starts == 0
        with client.person_session() as person:
            wait_for(lambda: person.read().get("detection"))
            wait_for(lambda: camera.frame)
            with client.session() as image:
                assert image.observe().metadata.owner_generation == camera.owner_generation
            media = VisionMediaClient(output / "vision.sock", project_root=output)
            assert media.observe_sync().image_bytes == jpeg
            saved = output / "photo.jpg"
            assert client.save_photo(saved).owner_generation == camera.owner_generation
            assert saved.read_bytes() == jpeg
            observer = skills.call("observe.open", {"ready_timeout_s": 2}, invocation_id="probe")
            handle = observer["handle"]
            recorder = skills.call("media.recorder.open", {"observer": handle, "pre_s": .1,
                "post_s": .1, "fps": 10., "output_dir": str(output / "clips")}, invocation_id="probe")
            backend.present = True
            event = wait_for(lambda: next((event for event in skills.call("observe.events",
                {"handle": handle}, invocation_id="probe")["events"] if event["kind"] == "qualified_presence"), None))
            skills.call("media.recorder.start_event_clip", {"handle": recorder["handle"], "event": event}, invocation_id="probe")
            completed = wait_for(lambda: next((clip for clip in skills.call("media.recorder.status",
                {"handle": recorder["handle"]}, invocation_id="probe")["clips"]
                if clip["status"] in {"COMPLETED", "PARTIAL", "FAILED"}), None))
            assert completed["status"] in {"COMPLETED", "PARTIAL"}, completed
            assert Path(completed["output"]).stat().st_size > 0
            # Abrupt SKILL connection close releases its observer but cannot
            # remove the independent PERSON consumer's demand.
            skills.close_invocation("probe")
            wait_for(lambda: owner.status()["consumers"] == 1)
            assert camera.running and camera.starts == 1
        wait_for(lambda: owner.status()["camera_state"] == "OFF")
        assert owner.status()["consumers"] == 0 and camera.stops == 1
        assert not any(name == "v3" or name.startswith("v3.") for name in sys.modules)
        print(json.dumps({"status": "PASS", "clip": completed["status"], "owner_starts": camera.starts,
            "owner_stops": camera.stops, "v3_imports": 0}))
    finally:
        skills.close()
        server.stop()
        owner.close()


if __name__ == "__main__":
    run(Path(sys.argv[1]), Path(sys.argv[2]))
