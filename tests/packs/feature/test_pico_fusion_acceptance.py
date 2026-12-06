"""Independent wheel/chassis truth through the original-time MCU/L3 boundary."""
from dataclasses import replace
import math

import numpy as np
import pytest

from rig import resolved_config
from test_pico_encoder_boundary import feedback, source, admitted
from test_v3_dual_frame_localization import observation
from v3.adapters.pico_drive import ProtocolFault
from v3.contracts import DataField
from v3.layers.l3_state_estimation import NativeStateEstimator


@pytest.mark.parametrize('motion', ('straight', 'slow', 'arc', 'rotation', 'slip', 'drop', 'reset'))
def test_original_count_truth_fusion_covariance_drop_and_reset(motion):
    cfg = resolved_config().runtime.composition.live_control.control.estimation
    estimator = NativeStateEstimator(cfg)
    left, right = (.15, .25) if motion == 'arc' else (-.2, .2) if motion == 'rotation' else (.2, .6) if motion == 'slip' else (.05, .05) if motion == 'slow' else (.2, .2)
    omega = 0. if motion == 'slip' else (right-left)/cfg.track_width_m
    v = (left+right)/2
    src, cache = source()
    previous_window = None
    seen_windows = set()
    slip_seen = False
    last_pose = None
    for tick in range(101):
        capture_ns = 1_000_000_000+tick*20_000_000
        o = feedback(tick, left_count=round(left*tick*.02/.001), right_count=round(right*tick*.02/.001),
            left_speed_um_s=round(left*1e6), right_speed_um_s=round(right*1e6),
            left_window_start_us=capture_ns//1000-40_000, right_window_start_us=capture_ns//1000-40_000,
            left_uncertainty_um_s=10_000, right_uncertainty_um_s=10_000)
        # A fresh telemetry packet may retain the same original fit window.
        if tick % 2:
            o = replace(o, feedback=replace(o.feedback, **previous_window))
        else:
            previous_window = {f'{side}_window_{part}_us': getattr(o.feedback, f'{side}_window_{part}_us')
                for side in ('left', 'right') for part in ('start', 'end')}
        f = o.feedback
        bounds = lambda side: (getattr(f, side+'_window_start_us')*1000-100_000,
            getattr(f, side+'_window_start_us')*1000+100_000,
            getattr(f, side+'_window_end_us')*1000-100_000,
            getattr(f, side+'_window_end_us')*1000+100_000)
        o = replace(o, left_window_host_ns=bounds('left'), right_window_host_ns=bounds('right'))
        cache[0] = o
        if motion == 'reset' and tick == 70:
            cache[0] = replace(o, feedback=replace(f, boot_id=124, left_count=0, right_count=0))
            with pytest.raises(ProtocolFault, match='IDENTITY'):
                admitted(src, tick)
            # A reset never becomes a zero-distance measurement or implicit
            # rebase. Continue only the already-closed missing-source frames.
        if motion == 'reset' and tick >= 70:
            frame = replace(frame, context=replace(frame.context, tick_id=tick, monotonic_ns=capture_ns+2_000_000),
                accepted=(), degraded_sources=('ENCODER',))
        else:
            frame = admitted(src, tick)
            wheel, heading = frame.accepted
            # Gyro physical interval fits the guaranteed original fit window.
            # With a repeated old window the new gyro correctly fails the joint
            # gate; it must not manufacture a second wheel update.
            measured = capture_ns-2_000_000
            heading = replace(heading, captured_monotonic_ns=measured,
                values=tuple(DataField(k, val) for k, val in dict(yaw_rad=omega*((measured-1_000_000_000)/1e9),
                    omega_rad_s=omega, confidence=1., omega_confidence=1., sample_time_qualified=True,
                    sample_time_latest_ns=measured+10_000, read_started_monotonic_ns=measured,
                    read_completed_monotonic_ns=measured+10_000).items()))
            frame = replace(frame, accepted=(heading,) if motion == 'drop' and 30 <= tick < 40 else (wheel, heading),
                degraded_sources=('ENCODER',) if motion == 'drop' and 30 <= tick < 40 else ())
        if motion == 'slip' and tick and tick % 25 == 0:
            # Independent scan registration sees a stationary chassis while
            # the slipping wheels continue accumulating counts. Wheel/gyro
            # disagreement alone is not a second slip detector.
            frame = replace(frame, accepted=frame.accepted+(observation('lidar_relative_motion', tick,
                frame.context.monotonic_ns, start_ns=frame.context.monotonic_ns-500_000_000,
                dx_m=0., dy_m=0., dyaw_rad=0., rmse_m=.001, observability=1.),))
        estimate = estimator(frame)
        matrix = np.array(estimate.covariance_5x5).reshape(5, 5)
        assert np.isfinite(matrix).all()
        assert matrix == pytest.approx(matrix.T, abs=1e-12)
        assert np.linalg.eigvalsh(matrix).min() >= -1e-12
        updates = [e for e in estimator.last_update_evidence if e.update_type == 'VELOCITY']
        assert len(updates) <= 1
        if updates:
            window = (f.left_window_start_us, f.left_window_end_us, f.right_window_start_us, f.right_window_end_us)
            assert window not in seen_windows
            seen_windows.add(window)
        if last_pose is not None:
            assert math.hypot(estimate.local_pose.x_m-last_pose.x_m, estimate.local_pose.y_m-last_pose.y_m) < .035
        last_pose = estimate.local_pose
        slip_seen |= estimate.localization_quality.slip_suspected
    assert len(seen_windows) >= 30
    if motion == 'slip':
        assert slip_seen
    elif motion != 'reset':
        t = 2.
        truth = (v*t, 0.) if not omega else (v/omega*math.sin(omega*t), v/omega*(1-math.cos(omega*t)))
        assert math.hypot(last_pose.x_m-truth[0], last_pose.y_m-truth[1]) < .015
        assert abs(math.atan2(math.sin(last_pose.yaw_rad-omega*t), math.cos(last_pose.yaw_rad-omega*t))) < .025
    anchor = estimator.checkpoint().local_filter.encoder_anchor
    if motion != 'reset':
        assert anchor.left_m == pytest.approx(round(left*2/.001)*.001)
        assert anchor.right_m == pytest.approx(round(right*2/.001)*.001)
