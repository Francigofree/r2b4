"""Original odometry source, atomic pose provenance and restart fences."""
from dataclasses import replace
import json
import socket
import subprocess
import sys

import pytest
from rig import ROOT

from r2b4_perception.odometry_protocol import (
    MAX_ODOMETRY_BYTES, PersonOdometry, encode_person_odometry, decode_person_odometry,
)
from r2b4_perception.following_perception import FollowingPerception
from tools.nav2_planner import _person_config, _resolved_config
from v3.adapters.slam_toolbox_transport import SlamOdometryPacket
from v3.slam_toolbox_bridge import person_odometry
from v3.adapters.nav2_navigation import Nav2NavigationClient, Nav2NavigationConfig, decode_packet
from v3.contracts import TickContext, CommandMode
from v3.contracts.navigation import Nav2NavigationRequest
from v3.nav2_navigation_bridge import same_navigation_session, validate_request


def observation(stamp=1_000_000_000, **changes):
    return replace(PersonOdometry(100, 42, 123, 2, 10, stamp, 1., 2., .3), **changes)


def epoch(packet):
    return dict(zip(("bridge_generation", "source_session_id", "source_pid", "odom_generation"), packet.epoch))


@pytest.fixture
def owner(monkeypatch):
    monkeypatch.setattr(FollowingPerception, "_receive", lambda self: None)
    value = FollowingPerception(_person_config(_resolved_config(ROOT)))
    value.start(2, source_session_id=42, source_pid=123)
    yield value
    value.close()


def test_actual_slam_producer_exports_one_original_pose_and_epoch(owner):
    original = SlamOdometryPacket(42, 123, 10, 1_000_000_000, 2, 1., 2., .3, True, True)
    packet = person_odometry(original, 100)
    assert packet == observation()
    assert decode_person_odometry(encode_person_odometry(packet)) == packet
    assert owner.receive_odometry(encode_person_odometry(packet), now_ns=1_010_000_000)
    pose, = owner.poses.samples
    assert (pose.monotonic_ns, pose.odom_generation, pose.x_m, pose.y_m, pose.yaw_rad) == (
        original.monotonic_ns, original.generation, original.x_m, original.y_m, original.yaw_rad)
    assert owner.snapshot()["odometry_epoch"] == epoch(packet)
    for bad in (replace(original, local_translation_valid=False), replace(original, heading_valid=False)):
        with pytest.raises(ValueError, match="qualified"):
            person_odometry(bad, 100)


def test_original_atomic_pose_drives_actual_person_fusion_without_timestamp_renewal(owner):
    import math
    original = SlamOdometryPacket(42, 123, 10, 1_000_000_000, 2, 1., 2., .3, True, True)
    assert owner.receive_odometry(encode_person_odometry(person_odometry(original, 100)),
        now_ns=1_010_000_000)
    owner.add_scan(original.monotonic_ns, ((2., -.04), (2., 0.), (2., .04)))
    owner._wire.append(dict(owner_generation="camera1", detection_status=dict(running=True, last_error=None),
        detection=dict(owner_generation="camera1", sequence=1, source_frame_sequence=1,
            measurement_monotonic_ns=original.monotonic_ns, completed_monotonic_ns=1_010_000_000,
            detections=[dict(confidence=.95, box=dict(xmin=.3, xmax=.7, ymin=.1, ymax=.9))],
            projections=[dict(left_bearing_rad=.1, right_bearing_rad=-.1)], geometry_state="DEGRADED")))
    target = owner.poll(1_020_000_000)
    assert target is not None
    assert target.x_m == pytest.approx(original.x_m+2*math.cos(original.yaw_rad))
    assert target.y_m == pytest.approx(original.y_m+2*math.sin(original.yaw_rad))
    assert target.measurement_ns == original.monotonic_ns
    assert target.valid_until_ns == original.monotonic_ns+owner.config["person_track_prediction_max_age_ns"]


@pytest.mark.parametrize("change", [dict(bridge_generation=101), dict(source_session_id=43),
    dict(source_pid=124), dict(odom_generation=3)])
def test_pose_source_restart_cannot_be_relabelled_as_the_requested_epoch(owner, change):
    assert owner.add_odometry(observation(), now_ns=1_010_000_000)
    restarted = observation(1_020_000_000, tick_id=11, **change)
    assert not owner.add_odometry(restarted, now_ns=1_030_000_000)
    assert owner.error == "PERSON_ODOMETRY_SOURCE_CHANGED"
    assert len(owner.poses.samples) == 1
    assert owner.poll(1_030_000_000) is None
    assert not owner.add_odometry(observation(1_040_000_000), now_ns=1_050_000_000)
    assert len(owner.poses.samples) == 1


def test_cold_restart_and_delayed_previous_epoch_packet_cannot_reset_the_new_source(owner):
    assert owner.add_odometry(observation(), now_ns=1_010_000_000)
    restarted = observation(1_020_000_000, source_session_id=43, source_pid=124, bridge_generation=101)
    assert not owner.add_odometry(restarted, now_ns=1_030_000_000)
    owner.start(2, source_session_id=43, source_pid=124)
    current = replace(restarted, measurement_ns=1_040_000_000, tick_id=11)
    assert owner.receive_odometry(encode_person_odometry(current), now_ns=1_050_000_000)
    assert not owner.add_odometry(observation(1_030_000_000), now_ns=1_060_000_000)
    assert owner.error is None
    assert owner.snapshot()["odometry_epoch"] == epoch(current)
    assert owner.poses.samples[-1].monotonic_ns == current.measurement_ns


def test_expired_future_and_duplicate_pose_do_not_renew_or_change_the_original_epoch(owner):
    first = observation()
    assert owner.add_odometry(first, now_ns=1_010_000_000)
    assert not owner.add_odometry(first, now_ns=1_020_000_000)
    assert not owner.add_odometry(observation(2_000_000_000, bridge_generation=101), now_ns=1_030_000_000)
    assert not owner.add_odometry(observation(1_010_000_000, bridge_generation=101), now_ns=2_000_000_000)
    assert owner.error is None
    assert owner.snapshot()["odometry_epoch"] == epoch(first)
    assert owner.poses.samples[-1].monotonic_ns == first.measurement_ns
    assert not owner.add_odometry(replace(first, x_m=3.), now_ns=1_040_000_000)
    assert owner.error == "PERSON_ODOMETRY_MEASUREMENT_REWRITTEN"


def test_new_mission_waits_for_its_own_original_source_before_binding(owner):
    assert owner.add_odometry(observation(), now_ns=1_010_000_000)
    owner.start(3, source_session_id=43, source_pid=124)
    assert not owner.add_odometry(observation(1_020_000_000), now_ns=1_030_000_000)
    assert owner.error is None and not owner.poses.samples
    assert owner.snapshot()["odometry_epoch"] is None
    current = observation(1_040_000_000, source_session_id=43, source_pid=124, odom_generation=3)
    assert owner.add_odometry(current, now_ns=1_050_000_000)
    assert owner.poses.samples[-1].odom_generation == 3


@pytest.mark.parametrize("data", ["[]", "{}", '{"schema":"one","schema":"two"}',
    "x"*(MAX_ODOMETRY_BYTES+1), "["*1000+"]"*1000])
def test_malformed_pose_never_leaves_a_live_target(owner, data):
    assert not owner.receive_odometry(data, now_ns=1_000_000_000)
    assert owner.error.startswith("PERSON_ODOMETRY_INVALID:")
    assert owner.target is None


@pytest.mark.parametrize("change", [dict(source_pid=True), dict(source_pid=2**32),
    dict(source_session_id=0), dict(odom_generation=-1), dict(measurement_ns=1.5),
    dict(x_m=True), dict(x_m=10**1000), dict(yaw_rad=float("nan")), dict(frame_id="map"), dict(extra=1)])
def test_wire_pose_requires_exact_bounded_scalar_fields(change):
    packet = json.loads(encode_person_odometry(observation()))
    with pytest.raises(ValueError):
        decode_person_odometry(json.dumps({**packet, **change}))


def test_follow_request_carries_the_actual_input_producer_identity_and_missing_identity_fails_closed(tmp_path):
    endpoint = str(tmp_path/"follow.sock")
    request = Nav2NavigationRequest(TickContext(10, 1_000_000_000), "mission", "follow", CommandMode.FOLLOW_PERSON,
        None, .3, .9, 2, 0)
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
        receiver.bind(endpoint)
        receiver.settimeout(.1)
        client = Nav2NavigationClient(Nav2NavigationConfig(endpoint), odometry_source_identity=(42, 123))
        try:
            client.submit(request)
            packet = decode_packet(receiver.recv(4096))
            validate_request(packet, request.context.monotonic_ns)
            assert (packet["odom_source_session_id"], packet["odom_source_pid"]) == (42, 123)
            assert not same_navigation_session(packet, {**packet, "odom_source_session_id": 43})
            with pytest.raises(ValueError, match="source identity"):
                validate_request({**packet, "odom_source_pid": None}, request.context.monotonic_ns)
        finally:
            client.close()
        missing = Nav2NavigationClient(Nav2NavigationConfig(endpoint))
        try:
            missing.submit(request)
            assert missing.poll(request.context).error == "FOLLOW_ODOMETRY_SOURCE_UNAVAILABLE"
        finally:
            missing.close()


def test_atomic_pose_protocol_import_and_execution_need_no_v3():
    script = '''
import sys
class Guard:
    def find_spec(self, name, *args):
        if name == "v3" or name.startswith("v3."):
            raise RuntimeError("unexpected executor import")
sys.meta_path.insert(0, Guard())
from r2b4_perception.odometry_protocol import PersonOdometry, encode_person_odometry, decode_person_odometry
value = PersonOdometry(1,2,3,4,5,6,0.,0.,0.)
assert decode_person_odometry(encode_person_odometry(value)) == value
'''
    subprocess.run([sys.executable, "-c", script], cwd=ROOT, check=True, capture_output=True)
