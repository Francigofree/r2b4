"""Nonblocking Nav2 velocity transport and original-evidence expiry."""
from dataclasses import replace
import math
import socket
import time

import pytest

from v3.adapters.nav2_navigation import (COMMAND_TTL_NS, SENSOR_MAX_AGE_NS, HEARTBEAT_MAX_AGE_NS, Nav2NavigationClient, Nav2NavigationConfig,
    decode_packet, encode_packet, request_packet)
from v3.contracts import CommandMode, GLOBAL_FRAME_ID, LOCAL_FRAME_ID, TickContext, Waypoint
from v3.contracts.navigation import Nav2NavigationRequest, Nav2NavigationStatus
from v3.nav2_navigation_bridge import (bounded_controller_velocity, controller_goal_parameters, controller_progress_angle, controller_velocity_parameters,
    fallback_status, validate_request, velocity_lifetime, velocity_request)
from v3.slam_toolbox_bridge import odometry_twist
from v3.adapters.slam_toolbox_transport import SlamOdometryPacket


def request(now=1_000_000_000, **changes):
    value = Nav2NavigationRequest(TickContext(10, now), "mission", "goal", CommandMode.NAVIGATE,
        Waypoint(1., 0.), .3, 1.4, 2, 5)
    return replace(value, **changes)


def reply_for(value, *, sequence=1, generation=100, **changes):
    result = dict(mission_id=value.mission_id, goal_id=value.goal_id,
        source_ns=value.context.monotonic_ns, source_tick_id=value.context.tick_id,
        frame_id=LOCAL_FRAME_ID, odom_generation=value.odom_generation,
        transform_revision=value.transform_revision, status="ACTIVE", worker_generation=generation,
        command_sequence=sequence, produced_ns=value.context.monotonic_ns+10_000_000,
        valid_until_ns=value.context.monotonic_ns+150_000_000,
        scan_measurement_ns=value.context.monotonic_ns-10_000_000,
        odom_measurement_ns=value.context.monotonic_ns-5_000_000,
        v_mps=.2, omega_rad_s=0., selected_goal=[1., 0., None], map_revision=1, child_goal_id=1)
    return {**result, **changes}


@pytest.fixture
def channel(tmp_path):
    path = str(tmp_path/"nav2.sock")
    server = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    server.settimeout(.2)
    server.bind(path)
    client = Nav2NavigationClient(Nav2NavigationConfig(path))
    try:
        yield client, server
    finally:
        client.close()
        server.close()


def send_reply(client, server, value, **changes):
    client.submit(value)
    packet, address = server.recvfrom(4096)
    expected = request_packet(value)
    if value.mode is CommandMode.FOLLOW_PERSON:
        expected.update(odom_source_session_id=42, odom_source_pid=123)
    assert decode_packet(packet) == expected
    server.sendto(encode_packet(reply_for(value, **changes)), address)
    return address


def test_latest_guidance_preserves_production_and_measurement_time(channel):
    client, server = channel
    value = request()
    send_reply(client, server, value)
    result = client.poll(TickContext(11, value.context.monotonic_ns+20_000_000))
    assert result.guidance.status is Nav2NavigationStatus.ACTIVE
    assert result.guidance.source_context == value.context
    assert result.guidance.scan_measurement_ns == value.context.monotonic_ns-10_000_000
    assert result.guidance.valid_until_ns == value.context.monotonic_ns+150_000_000


@pytest.mark.parametrize('mode,yaw', [(CommandMode.NAVIGATE, None),
    (CommandMode.NAVIGATE, .7), (CommandMode.EXPLORE, None)])
def test_controller_uses_requested_goal_tolerances_and_only_requested_yaw(mode, yaw):
    value = request(mode=mode, goal=None if mode is CommandMode.EXPLORE else Waypoint(1., 0., yaw),
        goal_tolerance_m=.08, yaw_tolerance_rad=.1)
    xy, angle = controller_goal_parameters(request_packet(value))
    assert 0 < xy <= (.3 if mode is CommandMode.EXPLORE else value.goal_tolerance_m)
    assert angle == math.pi if yaw is None else 0 < angle <= value.yaw_tolerance_rad


def test_angular_progress_is_limited_to_explicit_headings_and_resets_for_coverage():
    for mode, yaw, expected in ((CommandMode.EXPLORE, None, math.tau),
            (CommandMode.NAVIGATE, .17, .05), (CommandMode.EXPLORE, None, math.tau),
            (CommandMode.NAVIGATE, None, math.tau)):
        value = request(mode=mode,
            goal=None if mode is CommandMode.EXPLORE else Waypoint(0., 0., yaw))
        assert controller_progress_angle(request_packet(value)) == expected


def test_mission_linear_cap_does_not_scale_angular_cap_or_leak_between_missions():
    platform = (.45, -.20, 1.4)
    for mode, speed in (("EXPLORE", .45), ("NAVIGATE", .25), ("EXPLORE", .45)):
        packet = dict(mode=mode, max_v_mps=speed, max_omega_rad_s=.55)
        forward, omega = controller_velocity_parameters(packet, platform)
        assert (forward, omega) == (speed, .55)
    packet = dict(max_v_mps=.1, max_omega_rad_s=.6)
    assert controller_velocity_parameters(packet, platform) == (.1, .6)
    forward, omega = controller_velocity_parameters(dict(max_v_mps=.6, max_omega_rad_s=2.), platform)
    assert forward == platform[0] and 0 < omega <= platform[2]


@pytest.mark.parametrize("v,omega", [(0., 0.), (.4, 2.), (-.4, -2.), (.1, .2), (0., -3.)])
def test_native_controller_caps_only_reduce_components_and_preserve_the_checked_arc(v, omega):
    limited_v, limited_omega = bounded_controller_velocity(v, omega, .25, .6)
    assert abs(limited_v) <= min(abs(v), .25)
    assert abs(limited_omega) <= min(abs(omega), .6)
    assert limited_v*omega == pytest.approx(v*limited_omega)
    if v:
        assert limited_v*v > 0
    if omega:
        assert limited_omega*omega > 0


def test_completion_after_tick_closure_waits_without_revoking_fresh_guidance(channel):
    client, server = channel
    value = request()
    address = send_reply(client, server, value)
    before = client.poll(TickContext(11, value.context.monotonic_ns+20_000_000))
    newer = reply_for(value, sequence=2, produced_ns=value.context.monotonic_ns+41_000_000)
    server.sendto(encode_packet(newer), address)
    closed = client.poll(TickContext(12, value.context.monotonic_ns+40_000_000))
    assert closed.error is None and closed.guidance == before.guidance
    next_tick = client.poll(TickContext(13, value.context.monotonic_ns+60_000_000))
    assert next_tick.guidance.command_sequence == 2
    assert next_tick.guidance.produced_ns == newer['produced_ns']
    assert next_tick.guidance.valid_until_ns == newer['valid_until_ns']


def test_deferred_completion_cannot_survive_mission_change(channel):
    client, server = channel
    value = request()
    send_reply(client, server, value, produced_ns=value.context.monotonic_ns+41_000_000)
    assert client.poll(TickContext(11, value.context.monotonic_ns+20_000_000)).guidance is None
    client.submit(replace(value, mission_id='replacement'))
    assert client.poll(TickContext(12, value.context.monotonic_ns+60_000_000)).guidance is None


def test_ready_deferred_completion_is_visible_before_newer_post_closure_completion(channel):
    client, server = channel
    value = request()
    address = send_reply(client, server, value, produced_ns=value.context.monotonic_ns+21_000_000)
    assert client.poll(TickContext(11, value.context.monotonic_ns+20_000_000)).guidance is None
    server.sendto(encode_packet(reply_for(value, sequence=2,
        produced_ns=value.context.monotonic_ns+41_000_000)), address)
    current = client.poll(TickContext(12, value.context.monotonic_ns+40_000_000))
    assert current.guidance.command_sequence == 1
    assert current.error is None
    assert client.poll(TickContext(13, value.context.monotonic_ns+60_000_000)).guidance.command_sequence == 2


def test_periodic_pending_cannot_replace_unexpired_active_and_restart_v3_ramp(channel):
    client, server = channel
    value = request()
    send_reply(client, server, value)
    first = client.poll(TickContext(11, value.context.monotonic_ns+20_000_000)).guidance
    # Reproduce the live boundary: the 100 ms heartbeat is due while the
    # original ACTIVE still has 29.54 ms of validity, same admitted child.
    before_expiry = first.valid_until_ns-29_540_000
    assert fallback_status(before_expiry, first.valid_until_ns, terminal_status=None,
        fresh=True, lifecycle_active=True, action_active=True) is None
    retained = client.poll(TickContext(12, before_expiry)).guidance
    assert retained == first  # no new source time, sequence or TTL
    assert fallback_status(first.valid_until_ns, first.valid_until_ns, terminal_status=None,
        fresh=True, lifecycle_active=True, action_active=True) == 'PENDING'


@pytest.mark.parametrize('changes,expected', [
    ({'terminal_status': 'FAILED'}, 'FAILED'),
    ({'terminal_status': 'CANCELLED'}, 'CANCELLED'),
    ({'fresh': False}, 'STALE'),
    ({'lifecycle_active': False}, 'STALE'),
    ({'action_active': False}, 'PENDING'),
])
def test_terminal_sensor_loss_or_child_change_overrides_cached_active(changes, expected):
    state = dict(terminal_status=None, fresh=True, lifecycle_active=True, action_active=True)
    state.update(changes)
    assert fallback_status(100, 200, **state) == expected


@pytest.mark.parametrize("mutation", [dict(frame_id=GLOBAL_FRAME_ID), dict(v_mps=math.nan),
    dict(mission_id="old"), dict(odom_generation=1), dict(source_tick_id=11),
    dict(valid_until_ns=2_000_000_000)])
def test_invalid_future_or_superseded_result_cannot_supply_motion(channel, mutation):
    client, server = channel
    value = request()
    client.submit(value)
    _, address = server.recvfrom(4096)
    # JSON itself must allow NaN here to exercise the receiver validation.
    import json
    server.sendto(json.dumps(reply_for(value, **mutation)).encode(), address)
    assert client.poll(TickContext(11, value.context.monotonic_ns+20_000_000)).guidance is None


def test_generation_sequence_highwater_survives_invalid_packet(channel):
    client, server = channel
    value = request()
    address = send_reply(client, server, value, generation=200, sequence=10)
    context = TickContext(11, value.context.monotonic_ns+20_000_000)
    assert client.poll(context).guidance.worker_generation == 200
    server.sendto(b"{}", address)
    assert client.poll(context).error is not None
    server.sendto(encode_packet(reply_for(value, generation=100, sequence=100)), address)
    assert client.poll(context).guidance is None


def test_transport_failure_clears_previous_guidance_and_never_waits(channel):
    client, server = channel
    value = request()
    send_reply(client, server, value)
    context = TickContext(11, value.context.monotonic_ns+20_000_000)
    assert client.poll(context).guidance is not None
    server.close()
    start = time.monotonic()
    client.submit(replace(value, context=TickContext(12, value.context.monotonic_ns+60_000_000)))
    result = client.poll(TickContext(13, value.context.monotonic_ns+70_000_000))
    assert result.error and result.guidance is None
    assert time.monotonic()-start < .05


def test_mission_change_and_cancellation_clear_cached_velocity(channel):
    client, server = channel
    value = request()
    send_reply(client, server, value)
    context = TickContext(11, value.context.monotonic_ns+20_000_000)
    assert client.poll(context).guidance is not None
    client.submit(replace(value, mission_id="new"))
    assert client.poll(context).guidance is None
    server.recvfrom(4096)
    client.submit(None)
    packet, _ = server.recvfrom(4096)
    assert decode_packet(packet) == dict(operation="CANCEL", mission_id="new", goal_id="goal")


def test_tighter_mission_tolerance_is_sent_immediately_and_invalidates_old_velocity(channel):
    client, server = channel
    value = request()
    send_reply(client, server, value)
    context = TickContext(11, value.context.monotonic_ns+20_000_000)
    assert client.poll(context).guidance is not None
    tighter = replace(value, context=TickContext(11, value.context.monotonic_ns+20_000_000),
                      goal_tolerance_m=.02, yaw_tolerance_rad=.03)
    client.submit(tighter)
    packet, _ = server.recvfrom(4096)
    assert decode_packet(packet)["goal_tolerance_m"] == .02
    assert decode_packet(packet)["yaw_tolerance_rad"] == .03
    assert client.poll(TickContext(12, value.context.monotonic_ns+40_000_000)).guidance is None


@pytest.mark.parametrize("limits", [dict(max_v_mps=.25), dict(max_omega_rad_s=1.)])
def test_mission_cap_change_sends_immediately_and_invalidates_old_velocity(channel, limits):
    client, server = channel
    value = request()
    send_reply(client, server, value)
    assert client.poll(TickContext(11, value.context.monotonic_ns+20_000_000)).guidance is not None
    changed = replace(value, context=TickContext(11, value.context.monotonic_ns+20_000_000), **limits)
    client.submit(changed)
    packet, _ = server.recvfrom(4096)
    for key, limit in limits.items():
        assert decode_packet(packet)[key] == limit
    assert client.poll(TickContext(12, value.context.monotonic_ns+40_000_000)).guidance is None


def test_bridge_rejects_expired_invalid_mission_and_goal_packets():
    value = request()
    packet = request_packet(value)
    validate_request(packet, value.context.monotonic_ns)
    for change in (dict(source_ns=0), dict(frame_id=LOCAL_FRAME_ID), dict(goal=[math.inf, 0., None]),
                   dict(max_v_mps=True), dict(mode="TELEOP"), dict(odom_generation=-1),
                   dict(goal_tolerance_m=math.nan), dict(yaw_tolerance_rad=-.01)):
        with pytest.raises(ValueError):
            validate_request({**packet, **change}, value.context.monotonic_ns)


def test_velocity_ttl_cannot_renew_delayed_sensor_or_previous_goal():
    packet = request_packet(request())
    args = dict(now_ns=1_050_000_000, produced_ns=1_040_000_000,
                accepted_ns=1_010_000_000, scan_ns=950_000_000,
                odom_ns=1_030_000_000, tf_ns=1_020_000_000)
    assert velocity_lifetime(packet, **args) == min(
        args['produced_ns'] + COMMAND_TTL_NS, packet['source_ns'] + HEARTBEAT_MAX_AGE_NS,
        *(args[key] + SENSOR_MAX_AGE_NS for key in ('scan_ns', 'odom_ns', 'tf_ns')))
    for changes in (dict(scan_ns=args['now_ns']-SENSOR_MAX_AGE_NS-1), dict(odom_ns=1_060_000_000),
                    dict(accepted_ns=1_050_000_000), dict(produced_ns=1_060_000_000),
                    dict(tf_ns=0), dict(now_ns=1_400_000_000)):
        assert velocity_lifetime(packet, **{**args, **changes}) is None


def test_newer_heartbeat_keeps_original_request_lineage_and_command_deadline(channel):
    client, server = channel
    original = request()
    newer = replace(original, context=TickContext(11, original.context.monotonic_ns+60_000_000),
        transform_revision=original.transform_revision+1)
    history = []
    for value in (original, newer):
        client.submit(value)
        data, address = server.recvfrom(4096)
        history.append((decode_packet(data), address))
    produced, now = original.context.monotonic_ns+10_000_000, newer.context.monotonic_ns+10_000_000
    args = dict(now_ns=now, produced_ns=produced, accepted_ns=original.context.monotonic_ns,
        scan_ns=original.context.monotonic_ns-10_000_000,
        odom_ns=original.context.monotonic_ns, tf_ns=original.context.monotonic_ns)
    assert velocity_lifetime(history[-1][0], **args) is None  # reproduced old rejection
    binding = velocity_request(history, history[-1], produced)
    assert binding == history[0]
    deadline = velocity_lifetime(binding[0], **args)
    assert deadline == produced+200_000_000
    server.sendto(encode_packet(reply_for(original, produced_ns=produced,
        valid_until_ns=deadline)), binding[1])
    result = client.poll(TickContext(12, now))
    assert result.guidance.status is Nav2NavigationStatus.ACTIVE
    assert result.guidance.source_context == original.context
    assert result.guidance.transform_revision == original.transform_revision
    assert result.guidance.produced_ns == produced
    assert result.guidance.valid_until_ns == deadline


def test_velocity_binding_cannot_cross_goal_envelope_generation_or_expiry():
    packet = request_packet(request())
    history = [(packet, "original")]
    produced = packet["source_ns"]+10_000_000
    for change in (dict(mission_id="other"), dict(goal_id="other"), dict(odom_generation=3),
                   dict(goal=[2., 0., None]), dict(max_v_mps=.1), dict(max_omega_rad_s=.5)):
        newer = ({**packet, **change, "source_ns": produced+1}, "new")
        assert velocity_request(history+[newer], newer, produced) is None
    assert velocity_request(history, history[-1], packet["source_ns"]-1) is None
    assert velocity_request([], history[-1], produced) is None
    deadline = packet["source_ns"]+HEARTBEAT_MAX_AGE_NS
    args = dict(now_ns=deadline-10_000_000,
        produced_ns=deadline-20_000_000, accepted_ns=packet["source_ns"],
        scan_ns=deadline-30_000_000, odom_ns=deadline-30_000_000, tf_ns=deadline-30_000_000)
    assert velocity_lifetime(packet, **args) == deadline
    assert velocity_lifetime(packet, **{**args, "now_ns":deadline+1}) is None


def test_slam_odom_twist_uses_measurement_delta_and_same_generation():
    previous = SlamOdometryPacket(1, 2, 3, 1_000_000_000, 4, 0., 0., math.pi/2, True, True)
    current = replace(previous, monotonic_ns=1_050_000_000, tick_id=4, y_m=.01)
    assert odometry_twist(previous, current) == pytest.approx((.2, 0.))
    assert odometry_twist(None, current) is None
    for changes in (dict(generation=5), dict(local_translation_valid=False),
                    dict(monotonic_ns=1_200_000_000)):
        assert odometry_twist(previous, replace(current, **changes)) is None


@pytest.mark.parametrize("via_stop", [False, True])
def test_following_to_cruise_routes_cancel_and_ignores_late_other_owner(tmp_path, via_stop):
    nav, following = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM), socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    nav.settimeout(.2)
    following.settimeout(.2)
    nav_path, follow_path = str(tmp_path/'n'), str(tmp_path/'f')
    nav.bind(nav_path)
    following.bind(follow_path)
    client = Nav2NavigationClient(Nav2NavigationConfig(nav_path, following_socket_path=follow_path),
        odometry_source_identity=(42, 123))
    try:
        fp = request(mode=CommandMode.FOLLOW_PERSON, target_id='person-1',
            target_measurement_ns=990_000_000, target_valid_until_ns=1_300_000_000)
        addr = send_reply(client, following, fp, generation=200)
        assert client.poll(TickContext(11, 1_020_000_000)).guidance.worker_generation == 200
        if via_stop:
            client.submit(None)
            cancel, _ = following.recvfrom(4096)
            assert decode_packet(cancel) == dict(operation='CANCEL', mission_id=fp.mission_id, goal_id=fp.goal_id)
        rc = request(now=1_040_000_000, context=TickContext(12, 1_040_000_000),
            mode=CommandMode.EXPLORE, mission_id='cruise', goal=None)
        client.submit(rc)
        if not via_stop:
            cancel, _ = following.recvfrom(4096)
            assert decode_packet(cancel) == dict(operation='CANCEL', mission_id=fp.mission_id, goal_id=fp.goal_id)
        data, address = nav.recvfrom(4096)
        assert decode_packet(data) == request_packet(rc)
        nav.sendto(encode_packet(reply_for(rc, generation=100)), address)
        accepted = client.poll(TickContext(13, 1_060_000_000))
        assert accepted.guidance.mission_id == 'cruise'
        assert accepted.guidance.worker_generation == 100
        # Even malformed/stale FP packets cannot revoke the accepted RC command.
        following.sendto(b'broken', addr)
        following.sendto(encode_packet(reply_for(fp, sequence=99, generation=999)), addr)
        assert client.poll(TickContext(14, 1_080_000_000)) == replace(accepted, context=TickContext(14, 1_080_000_000))
    finally:
        client.close()
        nav.close()
        following.close()
