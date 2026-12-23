"""Offline evidence for map identity, truthful rendering and passive acquisition."""
import asyncio
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path

from PIL import Image
import pytest

from tools import semantic_map as export
from tools.slam_toolbox import finish_map_save
from r2b4_orchestration.world_model import PublicWorldModel, ValidityScope

NOW = 10_000_000_000
EPOCH = "test-boot"
SCOPE = {"map_id": "slam:" + "a"*32, "map_revision": "b"*64, "frame_id": export.FRAME}


def context(native=SCOPE):
    return {"clock_epoch": EPOCH, "runtime_pid": 12, "localization_generation": 1,
            "status_time_ns": NOW-10, "frame_ids": [export.FRAME],
            "local_geometry_usable": True, "global_position_usable": True,
            "global_pose": {"frame_id": export.FRAME, "x_m": .3, "y_m": .4, "yaw_rad": math.pi/2},
            "persistent_map": {"map_id": native["map_id"], "map_revision": native["map_revision"],
                               "mode": "localization", "localized": True, "bridge_generation": NOW-1000}}


def sources():
    world = PublicWorldModel(clock_ns=lambda: NOW, clock_epoch=EPOCH)
    for domain, name, source, confidence in (
            ("room_topology", "Konyha", "place_teaching:HUMAN", 1.),
            ("object_landmark", "szék", "object_memory", .6)):
        world.observe(domain, "location", {"name": name, "label": name, "frame_id": export.FRAME,
                      "x_m": .2, "y_m": .3, "state": "MOVING"}, domain=domain,
                      measurement_time_ns=NOW-100, observation_time_ns=NOW-50,
                      confidence=confidence, source=source, validity_scope=ValidityScope(**SCOPE))
    from r2b4_orchestration.spatial_service import SpatialService
    spatial = SpatialService(world, clock_ns=lambda: NOW).snapshot()
    spatial["active_context"] = context()
    return {"spatial": spatial, "world": world.snapshot().to_jsonable(), "navigation": None,
            "clock_epoch": EPOCH, "captured_monotonic_ns": NOW,
            "captured_wall_ns": 1_798_022_000_000_000_000, "source_kind": "TEST"}


def nav_raw():
    return {"running": True, "bridge_snapshot_status": {"fresh": True, "identity_verified": True},
            "bridge": {"worker_generation": NOW-800, "pid": 30, "action_kind": "NAVIGATE",
                "nav2_observation": {"schema": "R2B4_NAV2_OBSERVATION_V1", "observation_scope": "LIVE",
                    "worker_generation": NOW-800, "measurement_monotonic_ns": NOW-20, "active": True,
                    "selected_goal": [.8, .9, None], "path": {"frame_id": export.FRAME,
                        "measurement_monotonic_ns": NOW-100, "points": [[.1,.2],[.4,.5]], "truncated": False}}}}


@pytest.mark.parametrize("key,value", [("map_id", "slam:"+"c"*32), ("map_revision", "d"*64),
                                      ("frame_id", "odom"), ("map_id", None), ("map_revision", None)])
def test_each_scope_boundary_excludes_only_incompatible_evidence(key, value):
    data = sources()
    obj = next(e for e in data["spatial"]["entities"] if e["kind"] == "object")
    obj["facts"][0]["validity_scope"][key] = value
    scene = export.make_scene(data, SCOPE, historical=False)
    assert len(scene["places"]) == 1 and not scene["objects"]
    assert len(scene["excluded"]) == 1


def test_stale_uncertain_moving_and_original_timestamps_coexist():
    data = sources()
    scene = export.make_scene(data, SCOPE, historical=True)
    obj = scene["objects"][0]
    assert obj["old"] and obj["uncertain"] and obj["moving"]
    assert obj["measurement_time_ns"] == NOW-100 and obj["observation_time_ns"] == NOW-50
    assert obj["confidence"] == .6 and obj["state"] == "STALE"
    assert scene["robot"]["yaw_rad"] == math.pi/2 and scene["robot"]["historical"]
    assert not any(key in obj for key in ("width", "height", "radius", "polygon"))
    data["spatial"]["active_context"]["persistent_map"]["map_revision"] = None
    assert export.make_scene(data, SCOPE, historical=False)["robot"] is None


def test_nav_requires_same_native_session_owner_and_original_path_time():
    raw = nav_raw()
    before, after = context(), context()
    bound = export.bind_navigation(raw, before, after, SCOPE, NOW, EPOCH)
    data = sources()
    data["navigation"] = bound
    scene = export.make_scene(data, SCOPE, historical=False)
    assert scene["path"]["points"] == [[.1,.2],[.4,.5]]
    assert scene["goal"]["position"] == [.8,.9]
    for changed in ("map_revision", "bridge_generation"):
        bad = deepcopy(after)
        bad["persistent_map"][changed] = "different"
        assert export.bind_navigation(raw, before, bad, SCOPE, NOW, EPOCH) is None
    raw["bridge_snapshot_status"]["identity_verified"] = False
    assert export.bind_navigation(raw, before, after, SCOPE, NOW, EPOCH) is None
    raw = nav_raw()
    raw["bridge"]["nav2_observation"]["path"]["measurement_monotonic_ns"] = NOW-2000
    assert export.bind_navigation(raw, before, after, SCOPE, NOW, EPOCH)["path"] is None
    raw = nav_raw()
    raw["bridge"]["action_kind"] = "FOLLOW_PERSON"
    assert export.bind_navigation(raw, before, after, SCOPE, NOW, EPOCH)["goal"] is None


def test_live_collection_uses_only_two_read_requests(monkeypatch, tmp_path):
    from r2b4_orchestration import robot_sdk
    from tools import nav2_planner
    calls = []
    data = sources()
    class ReadOnlySDK:
        def __init__(self, **kwargs):
            self.socket_path = tmp_path / "robot.sock"
        async def read(self, resource):
            calls.append(resource)
            return data if resource == "robot.state" else context()
    monkeypatch.setattr(robot_sdk, "AsyncRobotSDK", ReadOnlySDK)
    monkeypatch.setattr(nav2_planner, "status", lambda root: nav_raw())
    monkeypatch.setattr(export.time, "monotonic_ns", lambda: NOW)
    monkeypatch.setattr(export, "host_clock_epoch", lambda: EPOCH)
    result = asyncio.run(export.live_sources(tmp_path, SCOPE))
    assert calls == ["robot.state", "spatial.context"]
    assert result["navigation"]["scope"] == SCOPE


def test_native_geometry_rotation_and_integrity_and_offline_reexport(tmp_path, monkeypatch):
    base = tmp_path / "runtime/slam_toolbox/maps/native"
    base.parent.mkdir(parents=True)
    Image.new("L", (40,30), 254).save(base.with_suffix(".pgm"))
    base.with_suffix(".yaml").write_text("image: native.pgm\nmode: trinary\nresolution: 0.05\norigin: [1, 2, 1.5707963267948966]\nnegate: 0\n")
    base.with_suffix(".posegraph").write_bytes(b"fixture graph")
    base.with_suffix(".data").write_bytes(b"fixture data")
    base.with_suffix(".json").write_text(json.dumps({"frame_id": export.FRAME, "width": 40, "height": 30,
        "resolution_m": .05, "stamp_sec": 1798022000, "stamp_nanosec": 1}))
    meta = finish_map_save(base, SCOPE["map_id"])
    (base.parent.parent / "active_map.json").write_text(json.dumps(dict(meta, name="native")))
    native = export.load_native(tmp_path)
    x,y = export.world_to_pixel((1., 3.), native, 1)
    assert x == pytest.approx(20) and y == pytest.approx(30)
    world = PublicWorldModel(clock_ns=lambda: NOW, clock_epoch=EPOCH)
    world.observe("place:one", "location", {"name": "Mért hely", "frame_id": export.FRAME, "x_m": .2, "y_m": .3},
        domain="room_topology", measurement_time_ns=NOW-100, observation_time_ns=NOW-10, confidence=1,
        source="place_teaching:HUMAN", validity_scope=ValidityScope(**{k:meta[k] for k in SCOPE}))
    state = tmp_path / "state.json"
    state.write_text(json.dumps(world.export_state()))
    original = hashlib.sha256(state.read_bytes()).digest()
    monkeypatch.setattr(export, "live_sources", lambda *a: pytest.fail("offline connected to robot"))
    output = tmp_path / "map.jpg"
    assert export.main(["export", "--offline", "--world-state", str(state), "--output", str(output)], project_root=tmp_path) == 0
    with Image.open(output) as image:
        assert image.format == "JPEG" and image.width > 40 and image.height > 30
    snapshot = export.read_json(output.with_suffix(".json"))
    assert len(snapshot["scene"]["places"]) == 1 and snapshot["scene"]["robot"] is None
    assert snapshot["scene"]["places"][0]["measurement_time_ns"] == NOW-100
    assert original == hashlib.sha256(state.read_bytes()).digest()
    rerender = tmp_path / "again.jpg"
    assert export.main(["export", "--offline", "--snapshot", str(output.with_suffix('.json')),
                        "--output", str(rerender)], project_root=tmp_path) == 0
    assert export.read_json(rerender.with_suffix(".json"))["scene"] == snapshot["scene"]
    base.with_suffix(".pgm").write_bytes(b"tampered")
    assert export.main(["export", "--offline", "--world-state", str(state), "--output", str(tmp_path/'bad.jpg')], project_root=tmp_path) == 2
    assert not (tmp_path/'bad.jpg').exists()
