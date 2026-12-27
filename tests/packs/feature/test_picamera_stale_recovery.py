"""Expired camera requests are discarded without losing the live owner."""
from __future__ import annotations

from contextlib import nullcontext
from queue import Queue
import sys
import threading
from types import SimpleNamespace

import pytest

from r2b4_perception.picamera2_camera import NativePicamera2Camera, Picamera2CameraConfig
from r2b4_perception.person_detection import NativePersonDetector
from r2b4_perception.vision_owner import CameraVisionOwner
from test_v3_person_detection_runtime_integration import (
    _empirical_geometry, _LiveSavingCamera, _SavingRequest,
)


class _QueuedCamera(_LiveSavingCamera):
    def __init__(self):
        super().__init__()
        self.requests = Queue()

    def capture_request(self):
        request = self.requests.get(timeout=2)
        if isinstance(request, Exception):
            raise request
        return request

    def stop(self):
        self.stopped = True
        self.requests.put(OSError("camera stopped"))


class _Request(_SavingRequest):
    def __init__(self, timestamp_ns, clock, received_ns):
        super().__init__(timestamp_ns)
        self.clock = clock
        self.received_ns = received_ns
        self.finished = threading.Event()

    def get_metadata(self):
        self.clock[0] = self.received_ns
        return super().get_metadata()

    def release(self):
        super().release()
        self.finished.set()


def _owner(monkeypatch, camera, clock, *, age_during_rectification=False, invalid_geometry=False):
    rectified_requests = []

    class Rectifier:
        def __init__(self, config):
            pass

        def rectify_packed(self, image_bytes, **kwargs):
            rectified_requests.append(image_bytes)
            if invalid_geometry:
                raise ValueError("invalid camera geometry")
            if age_during_rectification and len(rectified_requests) == 2:
                clock[0] = 1_500_000_001
            return SimpleNamespace(
                image_bytes=image_bytes, calibration_id="test-calibration",
                rectified_K=((500., 0., 320.), (0., 500., 180.), (0., 0., 1.)),
                rectification_duration_ns=1,
            )

    class MappedArray:
        def __init__(self, request, stream_name, **kwargs):
            self.request = request
            self.array = request.array

        def __enter__(self):
            return self

        def __exit__(self, *args):
            self.request.mapped = True

    monkeypatch.setitem(sys.modules, "picamera2", SimpleNamespace(MappedArray=MappedArray))
    monkeypatch.setattr("r2b4_perception.picamera2_camera.camera_device_lock", nullcontext)
    monkeypatch.setattr("r2b4_perception.picamera2_camera.CameraRectifier", Rectifier)
    owner = NativePicamera2Camera(
        Picamera2CameraConfig(), camera_geometry_config=_empirical_geometry(),
        picamera_factory=lambda index: camera, sensor_timestamp_mapper=lambda value: value,
        camera_controls_factory=lambda: {}, monotonic_ns=lambda: clock[0],
    )
    return owner, rectified_requests


@pytest.mark.parametrize("stale_stage", ["before_rectification", "after_rectification"])
@pytest.mark.parametrize("cancel_photo", [False, True])
def test_stale_request_is_released_and_next_fresh_frame_keeps_generation(
    monkeypatch, tmp_path, stale_stage, cancel_photo,
):
    clock = [100_000_000]
    camera = _QueuedCamera()
    after = stale_stage == "after_rectification"
    camera_owner, rectified = _owner(monkeypatch, camera, clock, age_during_rectification=after)
    detected_sensor_times = []

    class Backend:
        def detect(self, frame):
            detected_sensor_times.append(frame.sensor_timestamp_ns)
            return ()

    detector = NativePersonDetector(camera_owner, Backend(), monotonic_ns=lambda: clock[0])
    owner = CameraVisionOwner(lambda: camera_owner, lambda camera: detector, idle_grace_s=30)
    try:
        token = owner.acquire(person=True)
        generation = owner.generation
        initial = _Request(100_000_000, clock, 150_000_000)
        camera.requests.put(initial)
        assert initial.finished.wait(1)
        assert detector.wait_for_new_detection(timeout_s=1).source_frame_sequence == 1
        output = tmp_path / "photo.jpg"
        assert camera_owner.request_jpeg(output)
        stale = _Request(900_000_000 if after else 200_000_000, clock, 1_000_000_000)
        camera.requests.put(stale)
        assert stale.finished.wait(1), "expired request was not released"
        edge = camera_owner.get_edge_snapshot()
        assert edge.frame.sequence == edge.status.frame_sequence == 1
        assert edge.frame.measurement_monotonic_ns == 100_000_000
        assert edge.frame.completed_monotonic_ns == 150_000_000
        assert edge.status.frame_age_ns > 500_000_000
        assert edge.status.running and edge.status.last_error is None
        assert edge.status.stale_frame_drop_count == 1
        assert edge.status.last_stale_frame_lag_ns > 500_000_000
        assert len(rectified) == 1 + int(after)
        assert owner.status()["camera_stale_frame_drop_count"] == 1
        assert owner.status()["camera_last_stale_frame_lag_ns"] == edge.status.last_stale_frame_lag_ns
        assert detector.get_detection_snapshot().source_frame_sequence == 1
        assert detector.get_detection_status().running
        assert detected_sensor_times == [100_000_000]
        assert camera_owner.get_photo_status().pending
        if cancel_photo:
            camera_owner.cancel_jpeg(output)

        fresh = _Request(1_600_000_000, clock, 1_650_000_000)
        camera.requests.put(fresh)
        assert fresh.finished.wait(1)
        edge = camera_owner.get_edge_snapshot()
        assert edge.frame.sequence == edge.status.frame_sequence == 2
        assert edge.frame.sensor_timestamp_ns == 1_600_000_000
        assert edge.frame.measurement_monotonic_ns == 1_600_000_000
        assert edge.frame.completed_monotonic_ns == 1_650_000_000
        assert edge.frame.owner_generation == owner.generation == generation
        assert edge.status.running and edge.status.last_error is None
        assert edge.status.stale_frame_drop_count == 1
        detection = detector.wait_for_new_detection(after_sequence=1, timeout_s=1)
        assert detection is not None
        assert detection.source_frame_sequence == 2
        assert detection.measurement_monotonic_ns == 1_600_000_000
        assert detection.owner_generation == generation
        assert detected_sensor_times == [100_000_000, 1_600_000_000]
        assert detector.get_detection_status().running
        photo = camera_owner.get_photo_status()
        assert photo.saved_count == (0 if cancel_photo else 1)
        assert output.exists() is not cancel_photo
        if not cancel_photo:
            assert photo.last_metadata.source_sequence == 2
            assert photo.last_metadata.owner_generation == generation
        owner.release(token)
        assert owner.status()["consumers"] == 0
    finally:
        owner.close()
    assert not camera_owner.get_runtime_status().running


@pytest.mark.parametrize("failure", ["future", "regressive", "invalid_geometry", "read"])
def test_non_aging_camera_faults_still_terminate_acquisition(monkeypatch, failure):
    clock = [1_000_000_000]
    camera = _QueuedCamera()
    owner, _ = _owner(monkeypatch, camera, clock, invalid_geometry=failure == "invalid_geometry")
    try:
        assert owner.start()
        if failure == "regressive":
            stale = _Request(900_000_000, clock, 1_500_000_001)
            camera.requests.put(stale)
            assert stale.finished.wait(1)
            assert owner.get_runtime_status().stale_frame_drop_count == 1
        if failure == "read":
            camera.requests.put(OSError("device read failed"))
            # A returned edge with a runtime error is the worker's terminal
            # notification; no polling or timing assumptions are needed.
            edge = owner.wait_for_new_frame(timeout_s=1)
        else:
            timestamp = 1_100_000_000 if failure == "future" else 800_000_000
            request = _Request(timestamp, clock, 1_000_000_000)
            camera.requests.put(request)
            assert request.finished.wait(1)
            edge = owner.get_edge_snapshot()
        assert not edge.status.running
        assert edge.status.last_error
        assert edge.frame is None and edge.status.frame_sequence == 0
        assert edge.status.stale_frame_drop_count == int(failure == "regressive")
        expected = {"future": "future", "regressive": "did not increase",
                    "invalid_geometry": "invalid camera geometry", "read": "device read failed"}
        assert expected[failure] in edge.status.last_error
    finally:
        owner.stop()
