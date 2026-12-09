"""Planar SLAM covariance survives the compact source and delayed L3 path."""
import math
from dataclasses import replace

import pytest

from rig import resolved_config
from test_v3_dual_frame_localization import frame, observation
from test_robot_localization_boundary import external
from test_v3_slam_toolbox_transport import _accept, _pose, _scan
from v3.adapters.latest_lidar import (
    LatestLidarBackendConfig, NativeLatestLidarBackend, SLAM_CONFIDENCE_MODEL,
    SLAM_CONTRACT_ID, SLAM_TRANSPORT,
)
from v3.adapters.live_lidar import LidarPoseReading, NativeLidarConfig, NativeLidarSource
from v3.adapters.process_lidar_port import _slam_matcher_result
from v3.adapters.slam_toolbox_transport import SlamLocalizationReceiver
from v3.capture import encode_value
from v3.contracts import DeviceSample, GLOBAL_FRAME_ID, Pose2D, QualityState, TickContext
from v3.layers.l3_state_estimation import NativeStateEstimator, NativeEstimatorStateCheckpoint, _PoseFilter
from v3.replay import _decode_production_value


def ros_frame(tick, *, x=0., extra=()):
    f = frame(tick)
    return replace(f, accepted=f.accepted + (external(tick, f.context.monotonic_ns,
        estimate_monotonic_ns=f.context.monotonic_ns, x_m=x, y_m=0., yaw_rad=0.,
        v_mps=0., omega_rad_s=0., cov_0_0=.1, cov_1_1=.1),) + extra)


def slam_fix(tick, ns, **changes):
    values = dict(frame_id=GLOBAL_FRAME_ID, x_m=.1, y_m=.2, yaw_rad=.4,
        confidence=.8, r_scale=1., global_provider="slam_toolbox",
        slam_session_id=11, slam_bridge_generation=22, slam_generation=0,
        variance_x_m2=.08, variance_y_m2=.2, variance_yaw_rad2=.03)
    values.update(changes)
    return observation("lidar_pose", tick, ns, **values)


def test_anisotropic_slam_posterior_survives_source_capture_without_host_refusion(monkeypatch):
    config = resolved_config().runtime.composition.live_control.control.estimation
    receiver = SlamLocalizationReceiver(11, 250_000_000)
    receiver.remember_scan(_scan())
    packet = _pose(generation=0, variance_x_m2=.01, variance_y_m2=.20, variance_yaw_rad2=.005)
    assert _accept(receiver, packet, current_generation=0) is not None
    result = _slam_matcher_result(receiver, 2_040_000_000)
    raw = replace(_scan(), summary={
        "raw_safety_valid_point_count": 1,
        **{f"{side}_clearance_m": 1. for side in ("front", "rear", "left", "right")},
        **{f"{side}_observation_count": 1 for side in ("front", "rear", "left", "right")},
    })

    class Port:
        def get_matcher_result(self): return result
        def get_raw_scan_snapshot(self): return raw
        def stop(self): pass
        def get_runtime_status(self):
            return dict(matcher_contract_id=SLAM_CONTRACT_ID,
                matcher_confidence_model=SLAM_CONFIDENCE_MODEL,
                matcher_transport=SLAM_TRANSPORT, running=True,
                matcher_process_alive=True, driver_connected=True, health="OK")

    backend = NativeLatestLidarBackend(Port(), LatestLidarBackendConfig(
        250_000_000, global_backend="slam_toolbox", matcher_contract_id=SLAM_CONTRACT_ID,
        matcher_confidence_model=SLAM_CONFIDENCE_MODEL, matcher_transport=SLAM_TRANSPORT,
        pose_measurement_variance=config.lidar_measurement_variance))
    source = NativeLidarSource(backend, NativeLidarConfig("RPLIDAR_C1", .18, 250_000_000))
    snapshot = source.read(TickContext(8, 2_040_000_000))
    sample = next(item for item in snapshot.samples if item.kind == "lidar_pose")
    fields = {field.key: field.value for field in sample.values}
    assert (fields["variance_x_m2"], fields["variance_y_m2"], fields["variance_yaw_rad2"]) == (
        max(.01, config.lidar_measurement_variance[0]),
        max(.20, config.lidar_measurement_variance[1]),
        max(.005, config.lidar_measurement_variance[2]),
    )
    assert _decode_production_value(encode_value(sample), DeviceSample, "sample") == sample
    assert fields["global_provider"] == "slam_toolbox"
    assert fields["slam_session_id"] == packet.session_id
    def forbidden(*args, **kwargs):
        raise AssertionError("external owners must not run a host EKF")
    monkeypatch.setattr(_PoseFilter, "_predict", forbidden)
    monkeypatch.setattr(NativeStateEstimator, "_update_lidar", forbidden)
    estimator = NativeStateEstimator(config)
    baseline = NativeStateEstimator(config)
    estimator(ros_frame(0))
    baseline(ros_frame(0))
    f = ros_frame(1)
    fix = observation("lidar_pose", 1, f.context.monotonic_ns, **fields)
    estimate = estimator(replace(f, accepted=f.accepted + (fix,)))
    assert estimate.localization_quality.global_fix_status == "ACCEPTED"
    assert (estimate.global_pose.x_m, estimate.global_pose.y_m, estimate.global_pose.yaw_rad) == pytest.approx(
        (packet.x_m, packet.y_m, packet.yaw_rad))
    assert estimate.local_pose.x_m == estimate.local_pose.y_m == 0.
    baseline(f)
    assert estimator.checkpoint().local_filter == baseline.checkpoint().local_filter


def test_delayed_slam_anchor_uses_source_pose_covariance_and_restores_exactly():
    config = resolved_config().runtime.composition.live_control.control.estimation
    delayed = NativeStateEstimator(config)
    for tick in range(11):
        delayed(ros_frame(tick, x=.01*tick))
    checkpoint = delayed.checkpoint()
    current = NativeStateEstimator(config)
    current.restore(checkpoint)
    preview = NativeStateEstimator(config)
    preview.restore(checkpoint)
    f = ros_frame(11, x=.11)
    current_local = preview(f).local_pose
    measured = checkpoint.history[1]
    delta = measured.pose.inverse().apply(current_local.x_m, current_local.y_m, current_local.yaw_rad)
    measured_global = Pose2D(GLOBAL_FRAME_ID, .1, .2, .4)
    projected = measured_global.apply(*delta)
    a = delayed(replace(f, accepted=f.accepted + (slam_fix(12, measured.monotonic_ns),)))
    b = current(replace(f, accepted=f.accepted + (slam_fix(12, f.context.monotonic_ns,
        x_m=projected[0], y_m=projected[1], yaw_rad=projected[2]),)))
    assert a.localization_quality.global_fix_status == b.localization_quality.global_fix_status == "ACCEPTED"
    assert (a.global_pose.x_m, a.global_pose.y_m, a.global_pose.yaw_rad) == pytest.approx(
        (b.global_pose.x_m, b.global_pose.y_m, b.global_pose.yaw_rad))
    assert a.local_pose == b.local_pose
    assert (a.global_pose.x_m, a.global_pose.y_m, a.global_pose.yaw_rad) == pytest.approx(projected)
    assert a.localization_quality.global_sigma_m == pytest.approx(math.sqrt(.2))
    assert a.localization_quality.global_position_basis == "SLAM_SCAN_POSTERIOR"
    assert a.localization_quality.global_position is QualityState.GOOD
    assert a.covariance_5x5[0] > a.localization_quality.global_sigma_m**2
    assert a.localization_quality.global_fix_last_accepted_ns == measured.monotonic_ns
    assert a.localization_quality.global_fix_age_ns == f.context.monotonic_ns - measured.monotonic_ns
    restored = NativeStateEstimator(config)
    restored.restore(_decode_production_value(encode_value(delayed.checkpoint()),
        NativeEstimatorStateCheckpoint, "checkpoint"))
    for tick in range(12, 14):
        assert delayed(ros_frame(tick, x=.01*tick)) == restored(ros_frame(tick, x=.01*tick))


@pytest.mark.parametrize("changes", [dict(global_provider="native"), dict(slam_session_id=99),
    dict(slam_bridge_generation=99), dict(slam_generation=1), dict(frame_id="wrong")])
def test_rejected_source_and_republished_fix_cannot_refresh_anchor(changes):
    config = resolved_config().runtime.composition.live_control.control.estimation
    estimator = NativeStateEstimator(config)
    estimator(ros_frame(0, extra=(slam_fix(0, 1_000_000_000),)))
    anchor = estimator.checkpoint()
    rejected = estimator(ros_frame(1, extra=(slam_fix(1, 1_020_000_000, **changes),)))
    assert rejected.localization_quality.global_fix_status == "SOURCE_REJECTED"
    assert estimator.checkpoint().map_alignment == anchor.map_alignment
    assert estimator.checkpoint().slam_posterior == anchor.slam_posterior
    duplicate = estimator(ros_frame(2, extra=(slam_fix(99, 1_000_000_000),)))
    assert duplicate.localization_quality.global_fix_status == "INVALID_MEASUREMENT_TIME"
    assert duplicate.localization_quality.global_fix_last_accepted_ns == 1_000_000_000
    # Ongoing fresh local odometry cannot renew the global anchor.
    for tick in range(3, 104):
        stale = estimator(ros_frame(tick))
    assert stale.localization_quality.local_translation is QualityState.GOOD
    assert stale.localization_quality.global_position is QualityState.DEGRADED
    for tick in range(104, 304):
        stale = estimator(ros_frame(tick))
    assert stale.localization_quality.global_position is QualityState.LOST


def test_local_generation_loss_revokes_cached_slam_anchor():
    config = resolved_config().runtime.composition.live_control.control.estimation
    estimator = NativeStateEstimator(config)
    first = estimator(ros_frame(0, extra=(slam_fix(0, 1_000_000_000),)))
    assert first.localization_quality.global_position is QualityState.GOOD
    lost = estimator(ros_frame(2))  # Skipped control boundary: new odom generation.
    assert lost.localization_quality.global_position is QualityState.LOST
    assert lost.localization_quality.global_fix_last_accepted_ns is None
    assert estimator.checkpoint().slam_posterior is None
    old = estimator(ros_frame(3, extra=(slam_fix(3, 1_060_000_000),)))
    assert old.localization_quality.global_fix_status == "SOURCE_REJECTED"
    fresh = estimator(ros_frame(4, extra=(slam_fix(4, 1_080_000_000, slam_generation=1),)))
    assert fresh.localization_quality.global_fix_status == "ACCEPTED"
    assert fresh.localization_quality.global_fix_last_accepted_ns == 1_080_000_000


@pytest.mark.parametrize("changes", [dict(confidence=-.1), dict(r_scale=0.)])
def test_malformed_posterior_cannot_replace_accepted_anchor(changes):
    estimator = NativeStateEstimator(resolved_config().runtime.composition.live_control.control.estimation)
    estimator(ros_frame(0, extra=(slam_fix(0, 1_000_000_000),)))
    anchor = estimator.checkpoint().map_alignment
    with pytest.raises(ValueError):
        estimator(ros_frame(1, extra=(slam_fix(1, 1_020_000_000, **changes),)))
    assert estimator.checkpoint().map_alignment == anchor


@pytest.mark.parametrize("variances", ((0., .1, .1), (.1, float("nan"), .1), (.1, .1)))
def test_malformed_explicit_pose_variance_is_rejected(variances):
    with pytest.raises(ValueError):
        LidarPoseReading(0., 0., 0., pose_variance=variances)


def test_partial_explicit_observation_covariance_cannot_fall_back_to_scalar():
    estimator = NativeStateEstimator(resolved_config().runtime.composition.live_control.control.estimation)
    estimator(ros_frame(0))
    f = ros_frame(1)
    fix = observation("lidar_pose", 1, f.context.monotonic_ns, frame_id=GLOBAL_FRAME_ID,
        x_m=0., y_m=0., yaw_rad=0., confidence=1., r_scale=1., variance_x_m2=.1)
    with pytest.raises(ValueError, match="variance_y_m2"):
        estimator(replace(f, accepted=f.accepted + (fix,)))
