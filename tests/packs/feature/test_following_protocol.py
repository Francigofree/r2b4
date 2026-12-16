"""Native command/target attribution must survive delayed DDS delivery."""
import json
from collections import deque

import pytest

from r2b4_orchestration.following_protocol import decode_following_command
from v3.nav2_navigation_bridge import velocity_request, velocity_lifetime


def wire(**changes):
    return json.dumps(dict(stamp_ns=2_100_000_000, target_ns=2_000_000_000,
        frame_id='base_link', v_mps=.15, omega_rad_s=.1, controlled_stop=False, **changes))


def test_original_target_time_is_carried_atomically_with_velocity_and_standoff():
    data = json.loads(wire())
    command = decode_following_command(json.dumps(data), ros_offset_ns=1_000_000_000)
    assert (command.produced_ns, command.target_measurement_ns) == (1_100_000_000, 1_000_000_000)
    assert command.v_mps == .15
    data.update(v_mps=0., omega_rad_s=0., controlled_stop=True)
    stop = decode_following_command(json.dumps(data), ros_offset_ns=1_000_000_000)
    assert stop.controlled_stop and stop.target_measurement_ns == command.target_measurement_ns
    data.update(target_ns=0, controlled_stop=False)
    assert decode_following_command(json.dumps(data), ros_offset_ns=1_000_000_000).target_measurement_ns is None


@pytest.mark.parametrize('changes', [
    {'frame_id': ''}, {'stamp_ns': True}, {'stamp_ns': -1}, {'stamp_ns': 0},
    {'target_ns': 2_200_000_000}, {'target_ns': 0}, {'v_mps': True},
    {'v_mps': float('nan')}, {'controlled_stop': 1}, {'controlled_stop': True},
])
def test_malformed_or_unbound_native_command_never_acquires_provenance(changes):
    value = json.loads(wire()); value.update(changes)
    with pytest.raises(ValueError):
        decode_following_command(json.dumps(value), ros_offset_ns=1_000_000_000)


def test_duplicate_fields_and_oversized_native_packet_are_rejected():
    with pytest.raises(ValueError):
        decode_following_command(wire()[:-1]+',"target_ns":2000000001}', ros_offset_ns=0)
    with pytest.raises(ValueError):
        decode_following_command(' '*513, ros_offset_ns=0)


def test_old_target_command_cannot_borrow_a_newer_target_deadline():
    base = dict(mode='FOLLOW_PERSON', mission_id='m', goal_id='g', odom_generation=1,
        goal=[1.5, 0., None], goal_tolerance_m=.1, yaw_tolerance_rad=.1,
        max_v_mps=.25, max_omega_rad_s=.3, target_id='person-1')
    t1 = dict(base, source_ns=1_000_000_000, target_measurement_ns=990_000_000,
        target_valid_until_ns=1_190_000_000)
    t2 = dict(base, source_ns=1_100_000_000, target_measurement_ns=1_090_000_000,
        target_valid_until_ns=1_290_000_000)
    history = deque([(t1, 'client'), (t2, 'client')])
    # Native control still used T1, but its output arrives after the T2 update.
    produced = 1_120_000_000
    binding = velocity_request(history, history[-1], produced,
        target_measurement_ns=t1['target_measurement_ns'])
    assert binding[0] is t1
    until = velocity_lifetime(binding[0], now_ns=produced+1_000_000,
        produced_ns=produced, accepted_ns=900_000_000,
        scan_ns=1_110_000_000, odom_ns=1_110_000_000, tf_ns=1_110_000_000)
    assert until == t1['target_valid_until_ns']
    assert velocity_lifetime(binding[0], now_ns=until, produced_ns=produced,
        accepted_ns=900_000_000, scan_ns=1_110_000_000, odom_ns=1_110_000_000,
        tf_ns=1_110_000_000) is None
    assert velocity_request(history, history[-1], produced, target_measurement_ns=989_000_000) is None
    replacement = dict(t2, target_id='person-2')
    assert velocity_request(history, (replacement, 'client'), produced,
        target_measurement_ns=t1['target_measurement_ns']) is None
