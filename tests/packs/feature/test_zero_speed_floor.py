"""Live policy admits slow targets without relabelling calibration or quality."""
from dataclasses import replace

import pytest

from rig import healthy_localization, resolved_config
from v3.contracts import (AdmittedFrame, MotionObjective, MotionObjectiveKind,
    MotionValidity, RobotEstimate, TickContext, VelocityTarget, WorldSnapshot)
from v3.layers.l8_motion_realization import MotionRealizer
from v3.layers.l9_operational_constraints import OperationalConstraintLayer
from v3.layers.l10_chassis_control import DifferentialDriveKinematics
from v3.layers.l11_servo_control import WheelServoConfig, WheelServoController
from v3.replay import _migrate_legacy_resolved_config_snapshot
from v3.wheel_motion import WheelMotionLimits


def test_live_zero_floors_keep_measured_knots_and_historical_policy_separate():
    resolved = resolved_config()
    control = resolved.runtime.composition.live_control.control
    assert control.speed_map.minimum_continuous_speed_mps == 0.
    assert control.chassis_control.minimum_continuous_wheel_speed_mps == 0.
    assert control.navigation.minimum_planning_speed_mps == 0.
    assert control.operational_constraints.wheel_limits.target_floor_mps == 0.
    assert resolved.runtime.composition.motor_output.config_revision == 3
    assert (control.wheel_pi.velocity_unreliable_below_mps,
            control.wheel_pi.minimum_reliable_speed_mps) == (.13, .15)
    for curve in control.speed_map.curves:
        assert curve.points[0].speed_mps == .08  # no invented low-speed knot
    assert _migrate_legacy_resolved_config_snapshot({
        '__type__': 'WheelSpeedMap'})['minimum_continuous_speed_mps'] == .15
    assert _migrate_legacy_resolved_config_snapshot({
        '__type__': 'WheelSpeedMap', 'minimum_continuous_speed_mps': 0.
    })['minimum_continuous_speed_mps'] == 0.


@pytest.mark.parametrize('maximum', (.05, .005, 1e-8))
def test_zero_minimum_sampler_spends_every_nonzero_cell_inside_small_envelope(maximum):
    limits = WheelMotionLimits()
    samples = [limits.linear_sample(i, 5, maximum) for i in range(5)]
    assert samples[0] == 0.
    assert all(0 < a < b for a, b in zip(samples[1:], samples[2:]))
    assert samples[-1] == maximum
    for sign in (-1, 1):
        assert limits.constrain(sign*maximum, 0.) == (sign*maximum, 0.)
        assert limits.constrain(sign*maximum, 0., planning=True) == (sign*maximum, 0.)
    grid = tuple(limits.normal_samples(5, 11, maximum, .2, 0.))
    assert len(grid) == 55
    assert any(v > 0 and w == 0 for _, _, v, w in grid)


@pytest.mark.parametrize('speed', (.05, -.05, .005, -.005))
def test_slow_command_survives_l8_l9_l10_servo_without_transition_deadline(speed):
    control = resolved_config().runtime.composition.live_control.control
    realizer = MotionRealizer(control.motion_realization)
    limiter = OperationalConstraintLayer(control.operational_constraints)
    kinematics = DifferentialDriveKinematics(control.chassis_control)
    servo = WheelServoController(WheelServoConfig(
        control.operational_constraints.wheel_limits, 100_000_000))
    for tick in range(101):
        ctx = TickContext(tick, 1_000_000_000 + tick*20_000_000)
        validity = MotionValidity(ctx, ctx.monotonic_ns+100_000_000, 'odom', 'VELOCITY')
        estimate = RobotEstimate(ctx, 'odom', speed*tick*.02, 0., 0., speed, 0.,
            (0.,)*25, localization_quality=healthy_localization())
        world = WorldSnapshot(ctx, 'odom', tick, (), 0)
        objective = MotionObjective(ctx, 'slow', MotionObjectiveKind.VELOCITY,
            0, tick, 'COMMAND', None, VelocityTarget(speed, 0.),
            control.mission.default_constraints, validity=validity)
        motion = realizer.evaluate(objective, estimate, world)
        bounded = limiter.evaluate(motion, estimate)
        wheels = kinematics(bounded)
        request = servo(wheels, AdmittedFrame(ctx, (), ()))
        assert not request.motion_revoked
        assert wheels.velocity_transition_until_ns is None
        assert request.wheel_servo.valid_until_ns <= validity.valid_until_ns
        if tick > 10:
            assert (wheels.left_mps, wheels.right_mps) == pytest.approx((speed, speed))
    stop = realizer.evaluate(replace(objective, kind=MotionObjectiveKind.STOP,
        velocity_target=None), estimate, world)
    assert stop.requested_v_mps == stop.requested_omega_rad_s == 0.

