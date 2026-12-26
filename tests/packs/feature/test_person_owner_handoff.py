"""Independent person ownership, source epochs and canonical motion proposals."""
from copy import deepcopy
from dataclasses import replace
import json
import math
import socket
import subprocess
import sys
import threading
from types import SimpleNamespace

import pytest
from rig import ROOT

from r2b4_perception.face_person import FacePersonPolicy


def test_active_following_configuration_accepts_calibrated_zero_spin_floor():
    from rig import ROOT
    from v3.config import ConfigResolver
    from tools.nav2_planner import _person_config
    config = _person_config(ConfigResolver.for_project(ROOT).resolve())
    policy = FacePersonPolicy(align_tolerance_rad=config["face_align_tolerance_rad"],
        release_tolerance_rad=config["face_release_tolerance_rad"],
        heading_gain=config["face_heading_gain"],
        minimum_spin_rad_s=config["face_minimum_spin_rad_s"])
    assert policy.minimum_spin == config["face_minimum_spin_rad_s"]
from r2b4_perception.following_perception import FollowingPerception, FollowingTarget
from r2b4_perception.odometry_protocol import PersonOdometry
from r2b4_perception.person_protocol import PersonConsumers, compact_person_snapshot, PERSON_CONSUMER_TTL_NS
from r2b4_orchestration.person_client import PersonClient
from r2b4_orchestration.person_identity import (PersonIdentity, PersonTeaching, qualified_track_reference)
from r2b4_orchestration.semantic_projector import SemanticProjector
from r2b4_orchestration.spatial_service import SpatialService, SpatialQuery
from r2b4_orchestration.world_model import PublicWorldModel, WorldQuery
from r2b4_perception.person_tracker import TrackingPose


def production_config():
    # The production fusion values, without booting/configuring a runtime.
    raw = json.loads((ROOT/"conf/vezerles.json").read_text())["layers"]
    world, nav, motion = raw["world_model"], raw["navigation"], raw["motion_realization"]
    return {**{key: value for key, value in world.items() if key.startswith("person_") or key == "scan_history_max_age_ns"},
        "maximum_result_age_ns": 500_000_000, "maximum_scan_age_ns": 600_000_000,
        "acquisition_min_confidence": nav["follow_person_min_confidence"],
        "retention_min_confidence": nav["follow_person_retention_min_confidence"],
        "minimum_safe_distance_m": nav["follow_person_min_safe_distance_m"],
        "face_min_confidence": nav["face_person_min_confidence"],
        "face_align_tolerance_rad": nav["face_person_align_tolerance_rad"],
        "face_release_tolerance_rad": nav["face_person_release_tolerance_rad"],
        "face_heading_gain": motion["heading_gain"]}


@pytest.fixture
def config():
    return production_config()


def odom(stamp=1_000_000_000, **changes):
    return replace(PersonOdometry(100, 42, 123, 2, stamp//20_000_000, stamp, 0., 0., 0.), **changes)


def add_people(owner, stamp=1_000_000_000, *, sequence=1):
    owner.add_odometry(odom(stamp), now_ns=stamp+10_000_000)
    # Two distinct angular/range regions exercise the actual multi-person fusion.
    owner.add_scan(stamp, ((2., .45), (2., .5), (3., -.65), (3., -.7)))
    owner._wire.append(dict(owner_generation="camera1", detection_status=dict(running=True, last_error=None),
        detection=dict(owner_generation="camera1", sequence=sequence, source_frame_sequence=sequence,
            measurement_monotonic_ns=stamp, completed_monotonic_ns=stamp,
            detections=[dict(confidence=.95, box=dict(xmin=.2, xmax=.4, ymin=.1, ymax=.9)),
                        dict(confidence=.9, box=dict(xmin=.6, xmax=.8, ymin=.1, ymax=.9))],
            projections=[dict(left_bearing_rad=.3, right_bearing_rad=.15),
                         dict(left_bearing_rad=-.15, right_bearing_rad=-.3)], geometry_state="DEGRADED")))
    owner.poll(stamp+20_000_000)
    return compact_person_snapshot(owner, stamp+20_000_000)


@pytest.fixture
def owner(config, monkeypatch):
    monkeypatch.setattr(FollowingPerception, "_receive", lambda self: None)
    result = FollowingPerception(config)
    result.acquire("host", source_identity=(42, 123, 2))
    yield result
    result.close()


def test_shared_tracker_survives_face_stop_teaching_bound_follow_with_two_people(owner):
    state = add_people(owner)
    assert len(state["tracks"]) == 2
    generation = state["tracker_generation"]
    first, second = sorted(state["tracks"], key=lambda track: -track["confidence"])
    owner.start(2, source_session_id=42, source_pid=123, mode="FACE_PERSON")
    assert owner.poll(1_030_000_000).track_id == first["track_id"]
    # Canonical motion cancellation only drops this motion consumer.
    owner.end_motion()
    owner.release("motion")
    now = [1_030_000_000]
    world = PublicWorldModel(clock_ns=lambda: now[0], clock_epoch="boot")
    identity = PersonIdentity(world, clock_ns=lambda: now[0])
    with pytest.raises(ValueError, match="CLARIFICATION"):
        identity.teach(PersonTeaching("Anna", "choose"), person_state=state)
    taught = identity.teach(PersonTeaching("Anna", "selected", target_track_id=second["track_id"]), person_state=state)
    assert taught["target_track_id"] == second["track_id"]
    assert "runtime_pid" not in taught
    owner.start(2, second["track_id"], source_session_id=42, source_pid=123)
    target = owner.poll(1_040_000_000)
    assert target.track_id == second["track_id"]
    assert owner.tracker.generation == generation
    assert target.measurement_ns == second["measurement_monotonic_ns"]
    assert target.valid_until_ns == second["prediction_valid_until_ns"]
    assert qualified_track_reference(taught, compact_person_snapshot(owner, now[0]), now=now[0]) is not None


def test_demand_renewal_and_duplicate_teaching_never_renew_original_measurement(owner):
    consumers = PersonConsumers(owner)
    state = add_people(owner)
    clock = [1_030_000_000]
    world = PublicWorldModel(clock_ns=lambda: clock[0], clock_epoch="boot")
    identity = PersonIdentity(world, clock_ns=lambda: clock[0])
    request = PersonTeaching("Anna", "same", target_track_id=state["tracks"][0]["track_id"])
    result = identity.teach(request, person_state=state)
    expiry = result["expires_ns"]
    for stamp in (1_040_000_000, 1_100_000_000, expiry-1):
        clock[0] = stamp
        renewed = consumers.request(dict(operation="PERSON_ACQUIRE", consumer="sdk"), stamp)
        repeated = identity.teach(request, person_state=renewed)
        assert repeated["expires_ns"] == expiry
        assert repeated["measurement_time_ns"] == 1_000_000_000
    clock[0] = expiry
    expired = consumers.request(dict(operation="PERSON_ACQUIRE", consumer="sdk"), expiry)
    with pytest.raises(ValueError, match="LOST"):
        identity.validate_target(result, person_state=expired)
    assert identity.teach(request, person_state=expired)["follow_target_available"] is False


def test_source_restart_invalidates_old_binding_even_if_numeric_person_id_repeats(owner):
    state = add_people(owner)
    clock = [1_030_000_000]
    world = PublicWorldModel(clock_ns=lambda: clock[0], clock_epoch="boot")
    identity = PersonIdentity(world, clock_ns=lambda: clock[0])
    taught = identity.teach(PersonTeaching("Anna", "first", target_track_id=state["tracks"][0]["track_id"]), person_state=state)
    owner.start(3, source_session_id=43, source_pid=124)
    restarted = odom(1_040_000_000, bridge_generation=101, source_session_id=43, source_pid=124, odom_generation=3)
    owner.add_odometry(restarted, now_ns=1_050_000_000)
    owner.poll(1_050_000_000)
    next_state = compact_person_snapshot(owner, 1_050_000_000)
    assert next_state["tracker_generation"] != state["tracker_generation"]
    assert next_state["odometry_epoch"] != state["odometry_epoch"]
    assert qualified_track_reference(taught, next_state, now=1_050_000_000) is None
    clock[0] = 1_050_000_000
    with pytest.raises(ValueError, match="LOST"):
        identity.validate_target(taught, person_state=next_state)
    assert identity.resolve("Anna") == taught["entity_id"]


def test_tracker_loss_does_not_switch_bound_person_and_host_demand_can_recover(owner):
    state = add_people(owner)
    first = state["tracks"][0]
    owner.start(2, first["track_id"], source_session_id=42, source_pid=123)
    assert owner.poll(1_030_000_000).track_id == first["track_id"]
    assert owner.poll(first["prediction_valid_until_ns"]) is None
    assert owner.bound_track_id == first["track_id"]
    owner.add_odometry(odom(1_400_000_000, bridge_generation=101), now_ns=1_410_000_000)
    assert owner.error == "PERSON_ODOMETRY_SOURCE_CHANGED"
    owner.end_motion()
    owner.release("motion")
    owner.recover(1_420_000_000)
    assert owner.tracker.generation != state["tracker_generation"]
    assert owner.error is None and owner.consumers == {"host"}


def test_face_proposal_is_angular_only_hysteretic_and_expires_without_target_renewal():
    policy = FacePersonPolicy(align_tolerance_rad=.1, release_tolerance_rad=.2, heading_gain=1.8,
        minimum_spin_rad_s=.15)
    pose = TrackingPose(1_000_000_000, 0., 0., 0., 2)
    target = FollowingTarget("person-1:tracker", pose.monotonic_ns, 1_350_000_000, 2., 1.)
    omega, aligned = policy.propose(target, pose, now_ns=1_020_000_000, maximum_omega_rad_s=.6)
    assert 0 < omega <= .6 and not aligned
    aimed = replace(pose, yaw_rad=math.atan2(1., 2.)-.08)
    assert policy.propose(target, aimed, now_ns=1_030_000_000, maximum_omega_rad_s=.6) == (0., True)
    drift = replace(aimed, yaw_rad=aimed.yaw_rad-.08)
    assert policy.propose(target, drift, now_ns=1_040_000_000, maximum_omega_rad_s=.6) == (0., True)
    release = replace(aimed, yaw_rad=aimed.yaw_rad-.2)
    assert policy.propose(target, release, now_ns=1_050_000_000, maximum_omega_rad_s=.6)[0] > 0
    assert policy.propose(target, pose, now_ns=target.valid_until_ns, maximum_omega_rad_s=.6) is None
    assert policy.propose(target, pose, now_ns=1_060_000_000, maximum_omega_rad_s=.1) is None


def test_person_world_and_spatial_consumers_need_neither_motion_status_nor_capture(owner):
    state = add_people(owner)
    now = [1_030_000_000]
    world = PublicWorldModel(clock_ns=lambda: now[0], clock_epoch="boot")
    projector = SemanticProjector(world, clock_ns=lambda: now[0])
    spatial = SpatialService(world, clock_ns=lambda: now[0])
    projector.completed_person_state(state)
    spatial.completed_person_state(state)
    spatial.sync_world()
    result = spatial.query(SpatialQuery(require_current=True))
    assert len(result.entities) == 2
    assert all(fact.freshness == "FRESH" for entity in result.entities for fact in entity.facts)
    expiry = state["tracks"][0]["prediction_valid_until_ns"]
    now[0] = expiry
    assert not spatial.query(SpatialQuery(require_current=True)).entities


def test_person_consumer_expiry_releases_camera_without_ending_other_consumers(owner):
    leases = PersonConsumers(owner)
    leases.request(dict(operation="PERSON_ACQUIRE", consumer="sdk"), 1_000_000_000)
    leases.expire(1_000_000_000+PERSON_CONSUMER_TTL_NS)
    assert owner.tracker is not None and owner.consumers == {"host"}
    owner.release("host")
    assert owner.tracker is None


@pytest.mark.parametrize("manage_service", [False, True])
def test_person_client_uses_existing_endpoint_without_motion_or_capture(owner, tmp_path, monkeypatch, manage_service):
    add_people(owner)
    endpoint = str(tmp_path/"follow.sock")
    server = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    server.bind(endpoint)
    consumers = PersonConsumers(owner)
    calls = []
    from tools import following_server
    from r2b4_hardware import peripheral_client
    def peripherals(root, *, motion, stream):
        assert manage_service and motion is False and stream is False
        calls.append("read_only_peripherals")
        return SimpleNamespace(close=lambda: calls.append("peripherals_release"))
    monkeypatch.setattr(peripheral_client, "NativePeripheralClient", peripherals)
    monkeypatch.setattr(following_server, "acquire", lambda root, **kwargs: (calls.append("following_acquire") or
        dict(token="lease", identity=[10, "start"])))
    monkeypatch.setattr(following_server, "release", lambda root, lease: calls.append("following_release"))
    def respond():
        for _ in range(2):
            data, address = server.recvfrom(4096)
            request = json.loads(data)
            calls.append(request["operation"])
            result = consumers.request(request, 1_030_000_000)
            try:
                server.sendto(json.dumps(dict(request_id=request["request_id"], person=result)).encode(), address)
            except ConnectionRefusedError:
                assert request["operation"] == "PERSON_RELEASE"
    receiver = threading.Thread(target=respond)
    receiver.start()
    client = PersonClient(ROOT, endpoint=endpoint, manage_service=manage_service)
    try:
        assert client.snapshot()["tracker_generation"] == owner.tracker.generation
    finally:
        client.close()
        receiver.join(1.)
        assert client._cleanup_done.wait(1.)
        server.close()
    expected = ["PERSON_ACQUIRE", "PERSON_RELEASE"]
    if manage_service:
        expected = ["read_only_peripherals", "following_acquire", *expected,
            "following_release", "peripherals_release"]
    assert sorted(calls) == sorted(expected)
    assert client.cleanup_state == {"state": "CLOSED", "error": None}


def test_departed_observation_peer_does_not_interrupt_another_consumer(owner, tmp_path):
    from r2b4_navigation.navigation_bridge import reply_person_observation
    add_people(owner)
    consumers = PersonConsumers(owner)
    server, first, second = [socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) for _ in range(3)]
    a, b = str(tmp_path/"a.sock"), str(tmp_path/"b.sock")
    server.bind(str(tmp_path/"server.sock"))
    first.bind(a)
    second.bind(b)
    first.settimeout(.3)
    second.settimeout(.3)
    def request(operation, consumer, address):
        return reply_person_observation(server, dict(operation=operation, consumer=consumer, request_id=1),
                                        address, consumers, 1_030_000_000)
    try:
        assert request("PERSON_ACQUIRE", "a", a)
        first.recv(4096)
        assert request("PERSON_ACQUIRE", "b", b)
        second.recv(4096)
        first.close()
        assert not request("PERSON_RELEASE", "a", a)
        assert set(consumers.leases) == {"b"} and owner.tracker is not None
        assert request("PERSON_SNAPSHOT", "b", b)
        assert json.loads(second.recv(4096))["person"]["running"] is True
        assert request("PERSON_RELEASE", "b", b)
        second.recv(4096)
    finally:
        first.close()
        second.close()
        server.close()


def test_person_identity_and_tracking_import_without_v3_or_capture():
    script = '''
import sys
class Guard:
    def find_spec(self, name, *args):
        if name == "v3" or name.startswith("v3."):
            raise RuntimeError("unexpected executor import: "+name)
sys.meta_path.insert(0, Guard())
from r2b4_perception.following_perception import FollowingPerception
from r2b4_perception.person_protocol import PersonConsumers
from r2b4_perception.face_person import FacePersonPolicy
from r2b4_orchestration.person_identity import PersonIdentity
from r2b4_orchestration.person_client import PersonClient
from r2b4_orchestration.semantic_projector import SemanticProjector
from r2b4_orchestration.spatial_service import SpatialService
from r2b4_orchestration.search_person import SearchAnyPerson
'''
    subprocess.run([sys.executable, "-c", script], cwd=ROOT, check=True, capture_output=True)
