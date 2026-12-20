from __future__ import annotations
import threading
import time
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from r2b4_perception.litert_person_detector import (
    LiteRtPersonDetectorConfig,
    LiteRtSsdPersonDetector,
    _fit_rgb,
)
from r2b4_perception.person_detection import NativePersonDetector, PersonBox, PersonDetection

@dataclass(frozen=True)
class _Frame:
    sequence: int
    measurement_monotonic_ns: int
    width: int = 2
    height: int = 2
    pixel_format: str = 'RGB888'
    stride_bytes: int = 8
    image_bytes: bytes = bytes(range(16))

@dataclass(frozen=True)
class _Status:
    running: bool = True
    last_error: str | None = None

@dataclass(frozen=True)
class _Edge:
    status: _Status
    frame: _Frame | None

class _Camera:

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._frame: _Frame | None = None

    def publish(self, frame: _Frame) -> None:
        with self._condition:
            self._frame = frame
            self._condition.notify_all()

    def get_edge_snapshot(self):
        with self._condition:
            return _Edge(_Status(), self._frame)

    def wait_for_new_frame(self, after_sequence=0, timeout_s=1.0):
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while self._frame is None or self._frame.sequence <= after_sequence:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return _Edge(_Status(), self._frame)
                self._condition.wait(remaining)
            return _Edge(_Status(), self._frame)

class _Backend:

    def __init__(self) -> None:
        self.frames = []

    def detect(self, frame):
        self.frames.append(frame.sequence)
        return (PersonDetection(0.8, PersonBox(0.1, 0.2, 0.9, 0.7)), PersonDetection(0.6, PersonBox(0.2, 0.1, 0.8, 0.5)))

def _check_person_detector_publishes_frame_lineage_and_primary():
    camera = _Camera()
    backend = _Backend()
    detector = NativePersonDetector(camera, backend)
    assert detector.start()
    camera.publish(_Frame(11, 1000))
    result = detector.wait_for_new_detection(0, timeout_s=1.0)
    detector.stop()
    assert result is not None
    assert result.source_frame_sequence == 11
    assert result.measurement_monotonic_ns == 1000
    assert result.primary is not None
    assert result.primary.confidence == 0.8
    assert result.primary.box.center_x == pytest.approx(0.45)
    assert backend.frames == [11]

class _FakeInterpreter:

    def __init__(self, **kwargs) -> None:
        self.kwargs = kwargs
        self.input = None

    def allocate_tensors(self):
        pass

    def get_input_details(self):
        return [{'index': 1, 'shape': np.array([1, 2, 2, 3]), 'dtype': np.uint8, 'quantization': (0.0, 0), 'name': 'input'}]

    def get_output_details(self):
        return [{'index': 2, 'name': 'boxes'}, {'index': 3, 'name': 'classes'}, {'index': 4, 'name': 'scores'}, {'index': 5, 'name': 'count'}]

    def set_tensor(self, index, value):
        assert index == 1
        self.input = value

    def invoke(self):
        pass

    def get_tensor(self, index):
        values = {2: np.array([[[0.1, 0.2, 0.9, 0.8], [0.0, 0.0, 0.5, 0.5], [0.2, 0.3, 0.6, 0.7]]], dtype=np.float32), 3: np.array([[0.0, 3.0, 0.0]], dtype=np.float32), 4: np.array([[0.91, 0.99, 0.2]], dtype=np.float32), 5: np.array([3.0], dtype=np.float32)}
        return values[index]

def _check_litert_backend_filters_person_class_and_threshold(tmp_path: Path):
    model = tmp_path / 'model.tflite'
    model.write_bytes(b'fake')
    detector = LiteRtSsdPersonDetector(LiteRtPersonDetectorConfig(model_path=str(model), person_class_id=0, score_threshold=0.45, max_detections=5), interpreter_factory=_FakeInterpreter)
    frame = _Frame(1, 10)
    result = detector.detect(frame)
    assert len(result) == 1
    assert result[0].confidence == pytest.approx(0.91)
    assert result[0].box.xmin == pytest.approx(0.2)
import pytest

def _check_person_box_rejects_zero_area():
    with pytest.raises(ValueError):
        PersonBox(0.1, 0.2, 0.1, 0.8)

class _BrokenBackend:

    def detect(self, frame):
        raise RuntimeError('inference failed')

def _check_backend_failure_isolated_in_detector_status():
    camera = _Camera()
    detector = NativePersonDetector(camera, _BrokenBackend())
    detector.start()
    camera.publish(_Frame(3, 1000))
    deadline = time.monotonic() + 1.0
    status = detector.get_detection_status()
    while status.running and time.monotonic() < deadline:
        time.sleep(0.005)
        status = detector.get_detection_status()
    detector.stop()
    assert status.last_error is not None
    assert 'inference failed' in status.last_error
    assert detector.get_detection_snapshot() is None

def _check_picamera2_rgb888_memory_is_reordered_to_model_rgb(tmp_path: Path):
    model = tmp_path / 'model.tflite'
    model.write_bytes(b'fake')
    created = []

    class CapturingInterpreter(_FakeInterpreter):

        def __init__(self, **kwargs) -> None:
            super().__init__(**kwargs)
            created.append(self)
    detector = LiteRtSsdPersonDetector(LiteRtPersonDetectorConfig(model_path=str(model)), interpreter_factory=CapturingInterpreter)
    payload = bytes([10, 20, 30, 40, 50, 60, 0, 0, 70, 80, 90, 100, 110, 120, 0, 0])
    detector.detect(_Frame(1, 10, image_bytes=payload))
    assert created[0].input[0, 0, 0].tolist() == [30, 20, 10]
    assert created[0].input[0, 0, 1].tolist() == [60, 50, 40]
    detector.detect(_Frame(2, 20, pixel_format='BGR888', image_bytes=payload))
    assert created[0].input[0, 0, 0].tolist() == [10, 20, 30]
    assert created[0].input[0, 1, 0].tolist() == [70, 80, 90]


def test_person_resize_preserves_aspect_and_original_box_coordinates():
    # At the midpoint of each 2x2 input cell, bilinear interpolation is its
    # arithmetic mean. Nearest-neighbor would select the all-zero top-left.
    image = np.array(
        [
            [[0, 0, 0], [200, 80, 40], [0, 0, 0], [200, 80, 40]],
            [[100, 160, 240], [100, 80, 120], [100, 160, 240], [100, 80, 120]],
        ],
        dtype=np.uint8,
    )
    resized, scale = _fit_rgb(image, out_height=1, out_width=2)
    assert resized.shape == (1, 2, 3)
    assert resized.dtype == np.uint8
    assert resized.flags.c_contiguous
    assert resized.tolist() == [[[100, 80, 100], [100, 80, 100]]]
    # A wide input occupies the top half; padded rows are not image evidence.
    constant = np.full((2, 4, 3), [10, 20, 30], dtype=np.uint8)
    fitted, scale = _fit_rgb(constant, 4, 4)
    assert fitted.tolist() == [[[10, 20, 30]] * 4] * 2 + [[[0, 0, 0]] * 4] * 2
    assert scale == (2., 1.)


def test_padded_model_boxes_map_back_to_camera_and_padding_only_is_discarded(tmp_path):
    from dataclasses import replace
    model = tmp_path / 'model.tflite'
    model.write_bytes(b'fake')
    class PaddedInterpreter(_FakeInterpreter):
        def get_tensor(self, index):
            if index == 2:
                return np.array([[[.1, .2, .4, .8], [.6, .2, .9, .8], [.4, .1, .6, .7]]], dtype=np.float32)
            if index == 3:
                return np.array([[0, 0, 0]], dtype=np.float32)
            if index == 4:
                return np.array([[.9, .8, .7]], dtype=np.float32)
            return np.array([3], dtype=np.float32)
    backend = LiteRtSsdPersonDetector(LiteRtPersonDetectorConfig(model_path=str(model)),
        interpreter_factory=PaddedInterpreter)
    frame = replace(_Frame(1, 10), width=4, height=2, stride_bytes=12, image_bytes=bytes(24))
    actual = backend.detect(frame)
    assert len(actual) == 2
    assert actual[0].box.ymin == pytest.approx(.2)
    assert actual[0].box.ymax == pytest.approx(.8)
    assert actual[0].box.xmin == pytest.approx(.2)
    assert actual[0].box.xmax == pytest.approx(.8)
    assert actual[1].box.ymin == pytest.approx(.8)
    assert actual[1].box.ymax == 1.


@pytest.mark.parametrize('count', [0, 1])
def test_person_decode_respects_scalar_count_with_installed_model_output_names(tmp_path, count):
    model = tmp_path / 'model.tflite'
    model.write_bytes(b'fake')

    class ModelNamedInterpreter(_FakeInterpreter):
        def get_output_details(self):
            return [
                {'index': 2, 'name': 'StatefulPartitionedCall:3'},
                {'index': 3, 'name': 'StatefulPartitionedCall:2'},
                {'index': 4, 'name': 'StatefulPartitionedCall:1'},
                {'index': 5, 'name': 'StatefulPartitionedCall:0'},
            ]

        def get_tensor(self, index):
            # A high-score tail must never turn into a detection beyond count.
            values = {
                2: np.array([[[0.1, 0.2, 0.9, 0.8]] * 25], dtype=np.float32),
                3: np.zeros((1, 25), dtype=np.float32),
                4: np.full((1, 25), 0.9, dtype=np.float32),
                5: np.array([count], dtype=np.float32),
            }
            # Detection_PostProcess may return count0 with zero-filled vectors.
            # This must be an empty result, not a class/score inference error.
            if count == 0 and index in {2, 3, 4}:
                return np.zeros_like(values[index])
            return values[index]

    detector = LiteRtSsdPersonDetector(
        LiteRtPersonDetectorConfig(model_path=str(model)),
        interpreter_factory=ModelNamedInterpreter,
    )
    result = detector.detect(_Frame(1, 10))
    assert len(result) == count
    if result:
        assert result[0].confidence == pytest.approx(0.9)
        assert result[0].box.xmin == pytest.approx(0.2)


def _check_person_detector_preserves_frame_lineage_and_isolates_invalid_or_failed_evidence():
    _check_person_detector_publishes_frame_lineage_and_primary()
    _check_person_box_rejects_zero_area()
    _check_backend_failure_isolated_in_detector_status()


def test_person_detector_lineage_failure_filtering_and_camera_color_contract(tmp_path):
    _check_person_detector_preserves_frame_lineage_and_isolates_invalid_or_failed_evidence()
    _check_litert_backend_filters_person_class_and_threshold(tmp_path)
    _check_picamera2_rgb888_memory_is_reordered_to_model_rgb(tmp_path)


def test_tracking_candidates_share_one_inference_without_changing_qualified_detections(tmp_path):
    from dataclasses import replace
    from r2b4_perception.camera_geometry import camera_geometry_config_from_mapping

    model = tmp_path / 'model.tflite'
    model.write_bytes(b'fake')
    instances = []

    class CountingInterpreter(_FakeInterpreter):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            self.invocations = 0
            instances.append(self)

        def invoke(self):
            self.invocations += 1

    backend = LiteRtSsdPersonDetector(LiteRtPersonDetectorConfig(model_path=str(model)),
        interpreter_factory=CountingInterpreter)
    camera = _Camera()
    geometry = camera_geometry_config_from_mapping({
        'factory_profile': 'imx708_wide_noir',
        'mount': {'x_m': .05, 'y_m': 0., 'z_m': .19},
        'intrinsic': {'source': 'factory_nominal'},
    })
    detector = NativePersonDetector(camera, backend, all_objects=True,
        camera_geometry_config=geometry)
    detector.start()
    try:
        camera.publish(_Frame(17, 1000))
        result = detector.wait_for_new_detection(0, timeout_s=1.)
    finally:
        detector.stop()
    assert result is not None, detector.get_detection_status().last_error
    assert instances[0].invocations == 1
    assert [d.confidence for d in result.detections] == pytest.approx([.99, .91])
    assert [d.confidence for d in result.tracking_candidates] == pytest.approx([.99, .91, .2])
    assert result.primary.confidence == pytest.approx(.91)
    assert result.geometry_state == 'DEGRADED'
    assert len(result.tracking_projections) == 3
    assert result.projections == result.tracking_projections[:2]
    assert result.measurement_monotonic_ns == 1000
    # A missing projection or qualified detection cannot silently shift the
    # candidate/geometry correspondence on the process boundary.
    with pytest.raises(ValueError, match='preserve candidate ordering'):
        replace(result, tracking_projections=result.tracking_projections[:2])
    with pytest.raises(ValueError, match='include qualified detections'):
        replace(result, tracking_candidates=result.tracking_candidates[1:],
            tracking_projections=result.tracking_projections[1:])


@pytest.mark.parametrize('threshold', [-.1, .46, float('nan'), True])
def test_tracking_candidate_threshold_must_preserve_qualified_detection_pool(threshold):
    with pytest.raises(ValueError, match='tracking_score_threshold'):
        LiteRtPersonDetectorConfig(tracking_score_threshold=threshold)


def test_model_vocabulary_labels_reach_shared_object_detections(tmp_path):
    import zipfile
    model = tmp_path / 'model.tflite'
    model.write_bytes(b'fake')
    with zipfile.ZipFile(model, 'a') as archive:
        archive.writestr('labelmap.txt', 'person\nbicycle\ncar\ndining table\n')
    detector = LiteRtSsdPersonDetector(LiteRtPersonDetectorConfig(model_path=str(model)),
        interpreter_factory=_FakeInterpreter)
    detections = detector.detect_objects(_Frame(1, 10))
    assert {d.label for d in detections} == {'person', 'dining table'}
