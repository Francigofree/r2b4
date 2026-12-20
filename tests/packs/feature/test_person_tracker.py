"""Original-time fusion, bounded histories and immutable person identity."""
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys

import pytest
from rig import ROOT
from tools.nav2_planner import _person_config, _resolved_config
from r2b4_perception.person_fusion import PersonImageDetection
from r2b4_perception.person_tracker import (PersonImageObservation, PersonTracker,
    TrackingPose, TrackingPoseHistory, TrackingScan, image_observation_from_vision)
from r2b4_perception.following_perception import FollowingPerception


@pytest.fixture
def config():
    return {**_person_config(_resolved_config(ROOT)),
        "person_track_prediction_max_age_ns": 350_000_000, "person_track_max_age_ns": 500_000_000}


def pose(stamp=1_000_000_000, **kw):
    return replace(TrackingPose(stamp, 0., 0., 0., 2), **kw)


def image(stamp=1_000_000_000, sequence=1, **kw):
    return replace(PersonImageObservation("camera1", sequence, sequence, stamp, stamp,
        (PersonImageDetection(.95, .3, .7, .1, .9, .1, -.1),)), **kw)


def scan(stamp=1_000_000_000, x=2.):
    return TrackingScan(pose(stamp), ((x, 0.), (x, .04)))


def test_late_completed_geometry_fuses_after_newer_scan_without_changing_original_time(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    stamp = 1_000_000_000
    tracker.add_scan(scan(stamp+300_000_000, x=4.))
    original = image(stamp)
    assert not tracker.process(original, pose(stamp), now_ns=stamp+320_000_000)
    tracker.add_scan(scan(stamp))
    assert tracker.process(original, pose(stamp), now_ns=stamp+330_000_000)
    target, = tracker.tracks(stamp+330_000_000)
    assert target.x_m == 2.
    assert target.track_id.endswith(":worker1")
    assert target.measurement_monotonic_ns == stamp
    assert target.prediction_valid_until_ns == stamp+config["person_track_prediction_max_age_ns"]
    assert tracker.tracks(stamp+340_000_000) == (target,)
    assert not tracker.tracks(target.prediction_valid_until_ns)[0].usable_at(target.prediction_valid_until_ns)
    assert tracker.process(original, pose(stamp), now_ns=stamp+340_000_000)
    assert tracker.stats["images"] == 1


def test_original_measurement_and_generation_cannot_be_rewritten(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    tracker.add_scan(scan())
    with pytest.raises(ValueError, match="rewritten"):
        tracker.add_scan(scan(x=3.))
    with pytest.raises(ValueError, match="generation"):
        tracker.add_scan(replace(scan(), pose=pose(odom_generation=3)))
    assert tracker.process(image(), pose(), now_ns=1_010_000_000)
    with pytest.raises(ValueError, match="rewritten"):
        tracker.process(replace(image(), detections=()), pose(), now_ns=1_020_000_000)
    with pytest.raises(ValueError, match="generation"):
        tracker.process(image(vision_generation="camera2"), pose(), now_ns=1_020_000_000)
    with pytest.raises(ValueError, match="measurement"):
        tracker.process(image(sequence=2), pose(1_000_000_001), now_ns=1_020_000_000)


def test_future_or_expired_image_does_not_create_track(config):
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    tracker.add_scan(scan())
    assert not tracker.process(image(), pose(), now_ns=999_999_999)
    assert not tracker.process(image(completed_ns=1_030_000_000), pose(), now_ns=1_020_000_000)
    assert tracker.process(image(), pose(), now_ns=1_600_000_000)
    assert not tracker.tracks(1_600_000_000)
    assert tracker.stats["expired_images"] == 1


def test_pose_history_interpolates_shortest_yaw_and_never_extrapolates_or_bridges_dropout():
    history = TrackingPoseHistory(2)
    history.add(pose(yaw_rad=3.1))
    history.add(pose(1_040_000_000, x_m=.4, yaw_rad=-3.1))
    middle = history.lookup(1_020_000_000)
    assert middle.x_m == pytest.approx(.2)
    assert abs(middle.yaw_rad) == pytest.approx(3.141592653589793)
    assert history.lookup(999_999_999) is None
    assert history.lookup(1_040_000_001) is None
    history.add(pose(1_300_000_000))
    assert history.lookup(1_200_000_000) is None
    with pytest.raises(ValueError, match="rewritten"):
        history.add(pose(1_300_000_000, x_m=1.))
    with pytest.raises(ValueError, match="generation"):
        history.add(pose(1_320_000_000, odom_generation=3))


def wire(stamp=1_000_000_000, *, generation="camera1", sequence=1):
    return dict(owner_generation=generation, detection_status=dict(running=True, last_error=None),
        detection=dict(owner_generation=generation, sequence=sequence, source_frame_sequence=sequence,
            measurement_monotonic_ns=stamp, completed_monotonic_ns=stamp,
            detections=[dict(confidence=.95, box=dict(xmin=.3,xmax=.7,ymin=.1,ymax=.9))],
            projections=[dict(left_bearing_rad=.1,right_bearing_rad=-.1)], geometry_state="DEGRADED"))


def test_existing_vision_wire_preserves_qualified_horizontal_bearings_and_original_time():
    assert image_observation_from_vision(wire()) == image()
    state = wire()
    state["detection"]["geometry_state"] = "INVALID"
    state["detection"]["projections"] = []
    assert not image_observation_from_vision(state).detections
    state = wire()
    state["detection"]["owner_generation"] = "other"
    with pytest.raises(ValueError, match="generation"):
        image_observation_from_vision(state)


def test_following_binds_identity_through_loss_and_rejects_camera_restart(config):
    owner = FollowingPerception(config)
    owner.bind_motion()
    # Exercise the actual consumer with original wire snapshots, without I/O.
    owner.tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    owner.poses = TrackingPoseHistory(2)
    stamp = 1_000_000_000
    owner.add_pose(pose(stamp))
    owner.add_scan(stamp, scan().points)
    owner._wire.append(wire())
    first = owner.poll(stamp+10_000_000)
    assert first is not None
    assert owner.poll(stamp+20_000_000) == first
    assert owner.poll(first.valid_until_ns) is None
    assert owner.bound_track_id == first.track_id
    # A distant second person gets a new track; loss cannot switch subjects.
    later = stamp+600_000_000
    owner.add_pose(pose(later))
    owner.add_scan(later, ((4., 0.),))
    owner._wire.append(wire(later, sequence=2))
    assert owner.poll(later+10_000_000) is None
    assert owner.bound_track_id == first.track_id
    owner._wire.append(wire(later+20_000_000, generation="camera2", sequence=3))
    owner.add_pose(pose(later+20_000_000))
    assert owner.poll(later+30_000_000) is None
    assert "generation changed" in owner.error
    owner.close()
    snapshot = owner.snapshot()
    assert snapshot["running"] is False and snapshot["counters"]["images"] == 2
    assert snapshot["bound_track_id"] == first.track_id


def test_person_tracking_import_and_execution_need_no_v3(config):
    source = """
import importlib.abc,json,sys
class DenyV3(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'v3' or fullname.startswith('v3.'):
            raise AssertionError('V3 dependency: '+fullname)
sys.meta_path.insert(0,DenyV3())
from r2b4_perception.person_tracker import PersonTracker
from r2b4_perception.following_perception import FollowingPerception
tracker=PersonTracker(generation='test',odom_generation=1,config=json.loads(sys.argv[1]))
assert tracker.tracks(1)==()
assert FollowingPerception(json.loads(sys.argv[1])).snapshot()['error'] is None
"""
    result = subprocess.run([sys.executable,"-c",source,json.dumps(config)], cwd=ROOT,
        capture_output=True,text=True,timeout=10)
    assert result.returncode == 0, result.stderr


def test_original_fused_scan_expiry_survives_newer_physical_scans(config):
    config = {**config, "maximum_scan_age_ns": 200_000_000}
    tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    tracker.add_scan(scan(900_000_000))
    assert tracker.process(image(), pose(), now_ns=1_010_000_000)
    target, = tracker.tracks(1_010_000_000)
    assert target.prediction_valid_until_ns == 900_000_000+config["person_track_prediction_max_age_ns"]
    tracker.add_scan(scan(1_080_000_000))
    assert tracker.tracks(1_090_000_000)[0].prediction_valid_until_ns == target.prediction_valid_until_ns
    assert not tracker.tracks(target.prediction_valid_until_ns)[0].usable_at(target.prediction_valid_until_ns)


def test_person_session_holds_and_releases_existing_vision_demand(tmp_path):
    import time
    from r2b4_orchestration.vision_client import VisionClient
    from r2b4_perception.vision_media_socket import VisionMediaServer
    from tools.navigation_simulator.runtime import SyntheticVision
    camera = SyntheticVision()
    server = VisionMediaServer(camera, tmp_path/"vision.sock")
    server.start()
    try:
        session = VisionClient(tmp_path/"vision.sock").person_session()
        with session:
            state = session.read()
            assert state["owner_generation"] == camera.generation
            assert len(camera.consumers) == 1
            # Closing the consumer interrupts a blocking receive immediately.
            session.close()
        deadline = time.monotonic()+1.
        while camera.consumers and time.monotonic() < deadline:
            time.sleep(.01)
        assert not camera.consumers
    finally:
        server.stop()


def test_ros_consumer_launches_camera_with_explicit_native_python_and_clean_import_paths(tmp_path, monkeypatch):
    from r2b4_orchestration.vision_client import VisionClient
    import r2b4_orchestration.vision_client as module
    launches = []
    connected = object()
    attempts = []
    def connect(client, **options):
        attempts.append(1)
        if len(attempts) == 1:
            raise FileNotFoundError()
        return connected
    monkeypatch.setattr(VisionClient, "_connect", connect)
    monkeypatch.setattr(module.subprocess, "Popen", lambda command, **options: launches.append((command, options)))
    monkeypatch.setenv("PYTHONPATH", "/ros/python3.12/site-packages")
    monkeypatch.setenv("LD_LIBRARY_PATH", "/ros/lib")
    monkeypatch.setenv("PYTHONHOME", "/ros")
    client = VisionClient(tmp_path/"vision.sock", root=tmp_path, owner_python="/usr/bin/python3")
    assert client.connect() is connected
    command, options = launches[0]
    assert command[0] == "/usr/bin/python3"
    assert options["env"]["PYTHONPATH"] == str(tmp_path)
    assert "LD_LIBRARY_PATH" not in options["env"] and "PYTHONHOME" not in options["env"]


def test_following_receiver_fuses_original_existing_person_stream(config, tmp_path):
    import time
    from r2b4_orchestration.vision_client import VisionClient
    from r2b4_perception.vision_media_socket import VisionMediaServer
    from tools.navigation_simulator.runtime import SyntheticVision
    camera = SyntheticVision()
    camera.generation = "camera1"
    stamp = time.monotonic_ns()
    camera.latest = wire(stamp)["detection"]
    server = VisionMediaServer(camera, tmp_path/"vision.sock")
    owner = FollowingPerception(config, vision_client=VisionClient(tmp_path/"vision.sock"))
    server.start()
    try:
        owner.start(2, source_session_id=42, source_pid=123)
        owner.add_pose(pose(stamp))
        owner.add_scan(stamp,((2.,0.),))
        deadline = time.monotonic()+1.
        target = None
        while time.monotonic() < deadline and target is None:
            target = owner.poll(time.monotonic_ns())
            time.sleep(.005)
        assert owner.error is None, owner.error
        assert target is not None, owner.snapshot()
        assert target.measurement_ns == stamp
        assert owner.snapshot()["received_states"] > 0
    finally:
        owner.close()
        server.stop()


def test_older_unmatched_image_cannot_block_newer_qualified_person(config):
    owner = FollowingPerception(config)
    owner.bind_motion()
    owner.tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    owner.poses = TrackingPoseHistory(2)
    first_stamp=900_000_000
    owner.add_pose(pose(first_stamp))
    owner.add_scan(first_stamp,((2.,0.),))
    owner._wire.append(wire(first_stamp))
    first=owner.poll(first_stamp+10_000_000)
    assert first is not None
    for stamp in (1_000_000_000,1_080_000_000,1_180_000_000,1_280_000_000):
        owner.add_pose(pose(stamp))
    # The old image has neither the previous nor the new scan within skew.
    # A subsequent original image has its own qualified geometry already.
    owner.add_scan(1_280_000_000,((2.,0.),))
    owner._wire.append(wire(1_080_000_000,sequence=2))
    owner._wire.append(wire(1_280_000_000,sequence=3))
    target=owner.poll(1_300_000_000)
    assert target is not None and target.track_id == first.track_id
    assert target.measurement_ns == 1_280_000_000
    assert owner.tracker.stats["skipped_unready_images"] == 1
    assert not owner.pending_images


def test_perception_diagnostics_distinguish_received_processed_and_bound_evidence(config):
    owner = FollowingPerception(config)
    owner.bind_motion()
    owner.tracker = PersonTracker(generation="worker1", odom_generation=2, config=config)
    owner.poses = TrackingPoseHistory(2)
    stamp = 1_000_000_000
    owner.add_pose(pose(stamp))
    owner.add_scan(stamp,((2.,0.),))
    owner._wire.append(wire(stamp))
    target=owner.poll(stamp+10_000_000)
    later=stamp+200_000_000
    owner._wire.append(wire(later,sequence=2))
    # Received image has no completed pose/scan yet: diagnostics must not
    # relabel the processed image or bound target with its newer timestamp.
    assert owner.poll(later+10_000_000) == target
    snapshot=owner.snapshot()
    assert snapshot["latest_image"]["measurement_ns"] == later
    assert snapshot["processed_image"]["measurement_ns"] == stamp
    assert snapshot["target_observation"]["measurement_ns"] == stamp
    assert snapshot["counters"]["last_spatial_image_ns"] == stamp
    owner.close()
    assert owner.snapshot()["latest_image"] == snapshot["latest_image"]
