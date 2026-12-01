"""The ROS/Pico exploration reproducer must stay in the physical envelope."""
import random

import pytest

from rig import healthy_localization, resolved_config
from v3.contracts import MotionIntent, MotionValidity, RobotEstimate, TickContext
from v3.layers.l9_operational_constraints import OperationalConstraintLayer, OperationalConstraintsStateCheckpoint
from v3.layers.l10_chassis_control import DifferentialDriveKinematics


@pytest.mark.parametrize('linear_sign,angular_sign', ((1,1),(1,-1),(-1,1),(-1,-1)))
def test_body_axis_ramps_at_outer_wheel_cap_preserve_both_acceleration_and_speed(linear_sign, angular_sign):
    cfg = resolved_config().runtime.composition.live_control.control
    previous = (linear_sign*.43997323911637065, angular_sign*.7985761084263666)
    target = (linear_sign*.44967635906040665, angular_sign*.7440182228821663)
    limiter = OperationalConstraintLayer(cfg.operational_constraints)
    limiter.restore(OperationalConstraintsStateCheckpoint(TickContext(0, 1_000_000_000), *previous))
    # Checkpoint stores linear then angular state.
    context = TickContext(1, 1_020_000_000)
    motion = MotionIntent(context, *target, 100_000_000, cfg.mission.default_constraints,
        transition_allowed=True, motion_validity=MotionValidity(context, 1_120_000_000, 'R2B4_ODOM_LOCAL', 'NAV2'))
    estimate = RobotEstimate(context, 'R2B4_ODOM_LOCAL', 0., 0., 0., *previous, (0.,)*25,
        localization_quality=healthy_localization())
    output = limiter.evaluate(motion, estimate)
    wheels = DifferentialDriveKinematics(cfg.chassis_control)(output)
    limits = cfg.operational_constraints.wheel_limits
    assert max(abs(wheels.left_mps), abs(wheels.right_mps)) <= limits.maximum_mps
    assert abs(output.allowed_v_mps-previous[0]) <= cfg.operational_constraints.max_acceleration_mps2*.02+1e-12
    assert abs(output.allowed_omega_rad_s-previous[1]) <= cfg.operational_constraints.max_angular_acceleration_rad_s2*.02+1e-12
    for a,b in zip(limits.wheels(*previous), (wheels.left_mps, wheels.right_mps)):
        assert abs(b-a) <= cfg.operational_constraints.max_acceleration_mps2*.02+1e-12


def test_seeded_changes_along_wheel_cap_never_round_outside_servo_envelope():
    cfg = resolved_config().runtime.composition.live_control.control
    limits = cfg.operational_constraints.wheel_limits
    rng = random.Random(1050)
    pairs = [(rng.uniform(.32,.45), rng.uniform(.32,.45)) for _ in range(300)]
    pairs.append((.4297178445935249, .4304649055197835))
    for v1, v2 in pairs:
        previous = (v1, (limits.maximum_mps-v1)*2/limits.track_width_m)
        target = (v2, (limits.maximum_mps-v2)*2/limits.track_width_m)
        limiter = OperationalConstraintLayer(cfg.operational_constraints)
        limiter.restore(OperationalConstraintsStateCheckpoint(TickContext(0, 1_000_000_000), *previous))
        context = TickContext(1, 1_020_000_000)
        motion = MotionIntent(context, *target, 100_000_000, cfg.mission.default_constraints,
            transition_allowed=True, motion_validity=MotionValidity(context, 1_120_000_000, 'R2B4_ODOM_LOCAL', 'NAV2'))
        estimate = RobotEstimate(context, 'R2B4_ODOM_LOCAL', 0., 0., 0., *previous, (0.,)*25,
            localization_quality=healthy_localization())
        allowed = limiter.evaluate(motion, estimate)
        assert max(abs(w) for w in limits.wheels(allowed.allowed_v_mps, allowed.allowed_omega_rad_s)) <= limits.maximum_mps
