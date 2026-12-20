"""Production camera/detector configuration without motion-runtime dependencies."""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
import json
from pathlib import Path

from r2b4_orchestration.process_affinity import normalize_cpus
from .camera_geometry import CameraGeometryConfig, camera_geometry_config_from_mapping
from .picamera2_camera import Picamera2CameraConfig, picamera2_camera_config_from_mapping
from .litert_person_detector import LiteRtPersonDetectorConfig, litert_person_detector_config_from_mapping
from .photo_policy import PersonPhotoEvidenceConfig, person_photo_evidence_config_from_mapping


def _mapping(value, name):
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be an object")
    return value


def _positive_int(value, name):
    if type(value) is not int or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


@dataclass(frozen=True, slots=True)
class VisionConfig:
    camera_device: Picamera2CameraConfig | None
    camera_geometry: CameraGeometryConfig | None
    person_detection_backend: LiteRtPersonDetectorConfig | None
    maximum_frame_age_ns: int
    maximum_result_age_ns: int
    person_photo_evidence: PersonPhotoEvidenceConfig | None
    worker_cpus: tuple[int, ...] | None = None
    strict_affinity: bool = True


def vision_config_from_mapping(hardware: Mapping[str, object], *, maximum_frame_age_ns=250_000_000) -> VisionConfig:
    """Close only vision-owned fields, preserving production calibration rules."""
    hardware = _mapping(hardware, "hardware config")
    _positive_int(maximum_frame_age_ns, "camera maximum frame age")
    camera_device: Picamera2CameraConfig | None = None
    camera_geometry: CameraGeometryConfig | None = None
    camera_value = hardware.get("camera")
    if camera_value is not None:
        camera = _mapping(camera_value, "hardware config camera")
        enabled = camera.get("enabled", False)
        if type(enabled) is not bool:
            raise ValueError("hardware config camera.enabled must be bool")
        if enabled:
            if camera.get("provider", "picamera2") != "picamera2":
                raise ValueError("hardware config camera.provider must be picamera2")
            geometry_value = camera.get("geometry")
            if geometry_value is None:
                raise ValueError("enabled camera requires hardware config camera.geometry")
            camera_geometry = camera_geometry_config_from_mapping(
                _mapping(geometry_value, "hardware config camera.geometry")
            )
            camera_device = picamera2_camera_config_from_mapping(
                {key: item for key, item in camera.items() if key != "geometry"}
            )
            intrinsic = camera_geometry.intrinsic
            if intrinsic.source != "empirical" or not intrinsic.can_rectify:
                raise ValueError(
                    "enabled production camera requires empirical rectifiable K/D calibration"
                )
            if camera_device.stream_name != "lores" or camera_device.pixel_format not in {"RGB888", "BGR888"}:
                raise ValueError(
                    "canonical calibrated production stream must be packed RGB/BGR lores"
                )
            if camera_device.continuous_autofocus:
                raise ValueError(
                    "empirically calibrated production camera requires fixed focus"
                )
            if intrinsic.reference_lens_position is not None:
                if camera_device.fixed_lens_position is None:
                    raise ValueError("camera.fixed_lens_position is required by empirical calibration")
                tolerance = intrinsic.lens_position_tolerance or 1e-6
                if abs(camera_device.fixed_lens_position - intrinsic.reference_lens_position) > tolerance:
                    raise ValueError("camera fixed lens position differs from empirical calibration")

    person_detection_backend = None
    maximum_result_age_ns = 500_000_000
    person_photo_evidence = None
    person_value = hardware.get("person_detection")
    if person_value is not None:
        person = _mapping(person_value, "hardware config person_detection")
        allowed = {
            "enabled",
            "provider",
            "model_path",
            "person_class_id",
            "score_threshold",
            "tracking_score_threshold",
            "max_detections",
            "num_threads",
            "maximum_result_age_ns",
            "photo_evidence",
        }
        unknown = sorted(set(person) - allowed)
        if unknown:
            raise ValueError(
                "unknown hardware person_detection keys: " + ", ".join(unknown)
            )
        person_enabled = person.get("enabled", False)
        if type(person_enabled) is not bool:
            raise ValueError("hardware config person_detection.enabled must be bool")
        if person_enabled:
            if camera_device is None:
                raise ValueError("enabled person_detection requires enabled camera")
            backend_keys = {
                "enabled",
                "provider",
                "model_path",
                "person_class_id",
                "score_threshold",
                "tracking_score_threshold",
                "max_detections",
                "num_threads",
            }
            person_detection_backend = litert_person_detector_config_from_mapping(
                {key: person[key] for key in backend_keys if key in person}
            )
            maximum_result_age_ns = _positive_int(
                person.get("maximum_result_age_ns", 500_000_000),
                "hardware config person_detection.maximum_result_age_ns",
            )
            photo_value = person.get("photo_evidence")
            if photo_value is not None:
                parsed_photo = person_photo_evidence_config_from_mapping(photo_value)
                if parsed_photo.enabled:
                    person_photo_evidence = parsed_photo

    return VisionConfig(camera_device, camera_geometry, person_detection_backend,
        maximum_frame_age_ns, maximum_result_age_ns, person_photo_evidence)


def load_vision_config(project_root: str | Path) -> VisionConfig:
    """Read existing vision sections; motor, mapping and speed-map files are irrelevant."""
    conf = Path(project_root) / "conf"
    hardware = json.loads((conf / "hardver.json").read_text(encoding="utf-8"))
    control = _mapping(json.loads((conf / "vezerles.json").read_text(encoding="utf-8")), "control config")
    policy = _mapping(control.get("sensor_policy", {}), "sensor_policy")
    config = vision_config_from_mapping(hardware,
        maximum_frame_age_ns=policy.get("camera_maximum_frame_age_ns", 250_000_000))
    affinity = _mapping(control.get("runtime_affinity", {}), "runtime_affinity")
    enabled, strict = affinity.get("enabled", False), affinity.get("strict", True)
    if type(enabled) is not bool or type(strict) is not bool:
        raise ValueError("vision affinity enabled/strict must be bool")
    cpus = affinity.get("vision_cpus", [1])
    if not isinstance(cpus, (list, tuple)):
        raise ValueError("vision_cpus must be a sequence of CPU ids")
    cpus = normalize_cpus(tuple(cpus))
    # The shared scheduling policy reserves one CPU for motion control even
    # when this consumer resolves only its own role. Never place vision there.
    control_cpus = affinity.get("control_cpus", [3])
    if not isinstance(control_cpus, (list, tuple)):
        raise ValueError("control_cpus must contain one CPU id")
    control_cpus = normalize_cpus(tuple(control_cpus))
    if len(control_cpus) != 1 or set(cpus).intersection(control_cpus):
        raise ValueError("vision_cpus must be disjoint from the single control CPU")
    return replace(config, worker_cpus=cpus if enabled else None, strict_affinity=strict)
