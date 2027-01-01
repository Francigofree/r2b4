from __future__ import annotations

from copy import deepcopy
import json
import math
from pathlib import Path

import pytest

from r2b4_perception.camera_geometry import effective_geometry
from v3.config import ConfigResolver


ROOT = next(
    p for p in Path(__file__).resolve().parents
    if (p / "conf" / "hardver.json").is_file() and (p / "v3").is_dir()
)


def _documents():
    conf = ROOT / "conf"
    return tuple(
        json.loads((conf / name).read_text(encoding="utf-8"))
        for name in ("hardver.json", "fizika.json", "speed_map.json", "vezerles.json")
    )


def test_camera_geometry_has_one_config_authority_and_rejects_legacy_override():
    hardware, physics, speed_map, control = _documents()
    world_document = control["layers"]["world_model"]
    assert "person_camera_horizontal_fov_rad" not in world_document
    assert "person_camera_yaw_offset_rad" not in world_document

    resolved = ConfigResolver.from_documents(hardware, physics, speed_map, control)
    geometry = resolved.runtime.sensor_inputs.camera_geometry
    world = resolved.runtime.composition.live_control.control.world_model
    assert geometry is not None
    assert world.person_camera_horizontal_fov_rad == pytest.approx(
        math.radians(geometry.factory.horizontal_fov_deg)
    )
    assert world.person_camera_yaw_offset_rad == pytest.approx(
        math.radians(geometry.mount.yaw_deg)
    )
    hardware, physics, speed_map, control = _documents()
    control = deepcopy(control)
    control["layers"]["world_model"]["person_camera_horizontal_fov_rad"] = math.radians(66.0)
    with pytest.raises(ValueError, match="person_camera_horizontal_fov_rad"):
        ConfigResolver.from_documents(hardware, physics, speed_map, control)


def test_production_camera_mount_projects_upward_from_reported_floor_height():
    geometry = ConfigResolver.from_documents(*_documents()).runtime.sensor_inputs.camera_geometry
    projected = effective_geometry(geometry, output_width_px=640, output_height_px=360)
    assert projected.camera_origin_base_m == pytest.approx((0.05, 0.0, 0.21))
    axis = projected.pixel_to_base_ray(projected.cx_px, projected.cy_px)
    assert math.atan2(axis[2], math.hypot(*axis[:2])) == pytest.approx(math.radians(10.0))
    assert projected.ground_intersection(projected.cx_px, projected.cy_px) is None
    # A ray 30 degrees below the optical axis sees the floor 20 degrees down.
    floor = projected.ground_intersection(
        projected.cx_px, projected.cy_px + projected.fy_px * math.tan(math.radians(30.0)))
    assert floor == pytest.approx((0.05 + 0.21 / math.tan(math.radians(20.0)), 0.0, 0.0))
