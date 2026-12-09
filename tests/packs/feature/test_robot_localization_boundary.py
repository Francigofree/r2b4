"""External state is evidence, never a fallback filter or fresh heartbeat."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from rig import resolved_config
from v3.contracts import AdmittedFrame, DataField, Observation, QualityState, TickContext
from v3.layers.l3_state_estimation import NativeStateEstimator, _PoseFilter
from v3.capture import encode_value
from v3.replay import _decode_production_value
from v3.layers.l3_state_estimation import NativeEstimatorStateCheckpoint
from v3.robot_localization_bridge import output_packet


def external(tick=0, measured=1_000_000_000, **changes):
    values = dict(frame_id="R2B4_ODOM_LOCAL", child_frame_id="base_link", owner_generation="test-owner",
        wheel_measurement_ns=measured, imu_measurement_ns=measured,
        estimate_monotonic_ns=measured+10_000_000,
        x_m=.2, y_m=-.1, yaw_rad=.3, v_mps=.08, omega_rad_s=-.2)
    values.update({f"cov_{r}_{c}": .001 if r == c else 0. for r in range(5) for c in range(5)})
    values.update(changes)
    return Observation("local_odometry", "LOCAL_ODOMETRY", tick, measured,
                       tuple(DataField(k, v) for k, v in values.items()))


def frame(tick=0, *observations, degraded=()):
    return AdmittedFrame(TickContext(tick, 1_020_000_000+tick*20_000_000), observations, (), degraded_sources=degraded)


def config():
    return replace(resolved_config().runtime.composition.live_control.control.estimation,
                   local_provider="robot_localization")


def test_external_pose_is_not_reintegrated_and_checkpoint_restores_exact_acceptance(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("native prediction must not run")
    monkeypatch.setattr(_PoseFilter, "_predict", forbidden)
    estimator = NativeStateEstimator(config())
    first = estimator(frame(0, external()))
    assert first.local_pose.x_m == .2
    assert first.local_state_monotonic_ns == 1_010_000_000
    assert first.local_odometry_valid is True
    restored = NativeStateEstimator(config())
    restored.restore(_decode_production_value(encode_value(estimator.checkpoint()),
                                             NativeEstimatorStateCheckpoint, "checkpoint"))
    for tick in range(1, 21):
        f = frame(tick)
        actual = estimator(f)
        assert actual == restored(f)
        assert actual.local_pose == first.local_pose
    assert actual.localization_quality.local_translation is QualityState.LOST
    assert actual.localization_quality.heading is QualityState.LOST
    assert actual.v_mps == actual.omega_rad_s == 0
    assert actual.local_odometry_valid is False


@pytest.mark.parametrize("changes", [dict(frame_id="map"), dict(owner_generation="new-owner"),
    dict(wheel_measurement_ns=1_030_000_000), dict(estimate_monotonic_ns=2_000_000_000),
    dict(cov_0_0=-.01)])
def test_wrong_frame_generation_source_time_or_covariance_cannot_be_accepted(changes):
    estimator = NativeStateEstimator(config())
    estimator(frame(0, external()))
    with pytest.raises(ValueError):
        estimator(frame(1, external(1, **changes)))


def test_failed_owner_revokes_cached_pose_without_selecting_native_ekf():
    estimator = NativeStateEstimator(config())
    estimator(frame(0, external()))
    actual = estimator(frame(1, degraded=("LOCAL_ODOMETRY",)))
    assert actual.localization_quality.local_translation is QualityState.LOST
    assert actual.localization_quality.heading is QualityState.LOST
    assert actual.v_mps == 0
    assert actual.local_odometry_valid is False


def test_accumulated_coordinate_covariance_does_not_replace_current_motion_quality():
    estimator = NativeStateEstimator(config())
    measured = 1_000_000_000
    wheel = Observation("wheel_velocity", "WHEEL_ENCODERS", 1, measured,
        (DataField("left_mps", 0.), DataField("right_mps", 0.), DataField("trust", 1.)))
    imu = Observation("ekf_heading", "BNO055_IMU", 1, measured,
        (DataField("confidence", 1.), DataField("omega_confidence", 1.)))
    actual = estimator(frame(0, external(cov_0_0=.1, cov_1_1=.1, v_mps=0., omega_rad_s=0.), wheel, imu))
    assert actual.localization_quality.local_translation is QualityState.GOOD
    assert actual.localization_quality.heading is QualityState.GOOD
    # Cumulative/map uncertainty remains in the estimate, not erased to make
    # local quality GOOD. Staleness still independently revokes capability.
    assert actual.covariance_5x5[0] >= .1
    lost = estimator(frame(15))
    assert lost.localization_quality.local_translation is QualityState.LOST


def test_ros_output_preserves_planar_covariance_indices_and_measurement_time():
    pose_cov = [0.]*36
    twist_cov = [0.]*36
    for i, value in ((0, .1), (7, .2), (35, .3), (5, .012), (30, .012)):
        pose_cov[i] = value
    twist_cov[0], twist_cov[35] = .04, .05
    twist_cov[5] = twist_cov[30] = -.003
    message = NS(header=NS(frame_id="R2B4_ODOM_LOCAL", stamp=NS(sec=2, nanosec=0)), child_frame_id="base_link",
        pose=NS(pose=NS(position=NS(x=.2, y=.1), orientation=NS(x=0., y=0., z=0., w=1.)), covariance=pose_cov),
        twist=NS(twist=NS(linear=NS(x=.08), angular=NS(z=-.2)), covariance=twist_cov))
    packet = output_packet(message, offset_ns=1_000_000_000, generation=2, sequence=3,
                           wheel_ns=980_000_000, imu_ns=990_000_000)
    assert packet["measurement_ns"] == 980_000_000
    assert packet["estimate_monotonic_ns"] == 1_000_000_000
    assert packet["cov_0_2"] == packet["cov_2_0"] == .012
    assert packet["cov_3_4"] == packet["cov_4_3"] == -.003
    with pytest.raises(ValueError, match="predates"):
        output_packet(message, offset_ns=1_000_000_000, generation=2, sequence=3,
                      wheel_ns=1_010_000_000, imu_ns=990_000_000)
