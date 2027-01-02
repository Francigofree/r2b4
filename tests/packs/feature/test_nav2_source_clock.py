"""An impossible source time is a clock error, never ordinary sensor HOLD."""
import json

import pytest

from r2b4_navigation.navigation_bridge import require_sensor_time
from r2b4_navigation.diagnostics import Nav2Telemetry, Nav2ObservationSampler


def test_recorded_negative_source_time_fails_without_retiming_or_control():
    # Fourth live test, msg-000000000809: the source mapped to before boot,
    # despite a fresh DDS send/callback and an active lifecycle.
    measured, callback = -13_803_051_697, 53_153_599_188
    offset = 1_798_884_000_000_000_000
    telemetry = Nav2Telemetry(10, offset)
    telemetry.observe_callback("odometry", measured, callback,
        {"source_timestamp": offset+53_145_186_447,
         "received_timestamp": offset+53_145_945_447}, wall_ns=offset+callback)
    with pytest.raises(ValueError, match="NAV2_SENSOR_CLOCK_DOMAIN_INVALID"):
        require_sensor_time(measured)
    assert telemetry.odometry is None and telemetry.command_count == 0
    last = telemetry.callback_latency()["odometry"]["last"]
    assert last["measurement_ns"] == measured
    assert last["measurement_ros_ns"]-offset == measured
    assert last["callback_wall_ns"]-callback == offset
    # A positive old sample retains its original age. This guard grants no
    # freshness; the existing sensor/admission fences still decide that.
    require_sensor_time(1)
    assert telemetry.odometry is None


def test_capture_keeps_both_clock_offsets_without_touching_sensor_admission(tmp_path):
    now = 1_000_000_000
    sampler = Nav2ObservationSampler(tmp_path)
    sampler.slam_path.parent.mkdir(parents=True, exist_ok=True)
    offset = 1_700_000_000_000_000_000
    sampler.slam_path.write_text(json.dumps(dict(state="ACTIVE", bridge_generation=10,
        observed_monotonic_ns=now, ros_offset_ns=offset)))
    assert sampler._slam(now)["ros_offset_ns"] == offset
    telemetry = Nav2Telemetry(20, offset+66_900_000_000)
    row = telemetry.snapshot(now, scan_ns=0, odom_ns=0, tf_ns=0, active=True,
        robot_pose=None, state={"state": "ACTIVE"})
    assert row["ros_offset_ns"] == offset+66_900_000_000
    assert not row["sensor_freshness"]["fresh"]
    assert row["sensor_measurement_ns"] == dict(scan=0, odometry=0, tf=0)
