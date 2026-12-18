"""L8 closed-loop realization of the selected motion objective."""

from __future__ import annotations

import math
from dataclasses import dataclass
from r2b4_motion.wheel_motion import WheelMotionLimits
from r2b4_motion.contracts.temporal import ControlContinuityState, classify_control_continuity

from r2b4_motion.contracts import (
    MotionIntent,
    MotionObjective,
    MotionObjectiveKind,
    RobotEstimate,
    LocalizationRequirement,
    TickContext,
    VelocityTarget,
    VelocitySource,
    Waypoint,
    WorldSnapshot,
)


@dataclass(frozen=True, slots=True)
class MotionRealizationConfig:
    cruise_v_mps: float
    distance_gain: float
    heading_gain: float
    max_requested_omega_rad_s: float
    heading_stop_threshold_rad: float
    max_world_freshness_ns: int
    horizon_ns: int
    cross_track_gain: float
    angular_velocity_gain: float
    max_tracking_correction_rad_s: float
    max_control_gap_ns: int
    wheel_limits: WheelMotionLimits = WheelMotionLimits()

    def __post_init__(self) -> None:
        positive = (
            self.cruise_v_mps,
            self.distance_gain,
            self.max_requested_omega_rad_s,
            self.heading_stop_threshold_rad,
            self.horizon_ns,
            self.max_control_gap_ns,
        )
        if any(not math.isfinite(value) or value <= 0 for value in positive):
            raise ValueError("motion realization gains, limits and horizon must be positive")
        # Zero is an explicit tuning experiment: disable an individual feedback
        # term or the tracking correction, while feed-forward and caps remain.
        for name in ("heading_gain", "cross_track_gain", "angular_velocity_gain",
                     "max_tracking_correction_rad_s"):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and non-negative")
        if self.max_world_freshness_ns < 0:
            raise ValueError("freshness limit cannot be negative")


@dataclass(frozen=True, slots=True)
class MotionRealizationStateCheckpoint:
    last_context: TickContext | None = None
    frame_id: str | None = None
    velocity_target: VelocityTarget | None = None
    reference: Waypoint | None = None


class MotionRealizer:
    __slots__ = ("_config", "_state")

    def __init__(
        self,
        config: MotionRealizationConfig,
    ) -> None:
        self._config = config
        self._state = MotionRealizationStateCheckpoint()

    def checkpoint(self) -> MotionRealizationStateCheckpoint:
        return self._state

    def restore(self, checkpoint: MotionRealizationStateCheckpoint) -> None:
        if not isinstance(checkpoint, MotionRealizationStateCheckpoint):
            raise TypeError("checkpoint must be MotionRealizationStateCheckpoint")
        values = (checkpoint.last_context, checkpoint.frame_id,
                  checkpoint.velocity_target, checkpoint.reference)
        if any(value is None for value in values) and any(value is not None for value in values):
            raise ValueError("motion reference checkpoint must be complete or empty")
        if checkpoint.reference is not None and checkpoint.reference.yaw_rad is None:
            raise ValueError("motion reference requires heading")
        self._state = checkpoint

    def evaluate(
        self,
        objective: MotionObjective,
        estimate: RobotEstimate,
        world: WorldSnapshot | None = None,
    ) -> MotionIntent:
        estimate = estimate.in_local_frame()
        if objective.context != estimate.context or (world is not None and objective.context != world.context):
            return self._stopped(objective, "CONTEXT_MISMATCH")
        frame_id = estimate.frame_id if world is None else world.frame_id
        if world is None and objective.kind not in (MotionObjectiveKind.STOP, MotionObjectiveKind.VELOCITY):
            return self._stopped(objective, "VELOCITY_ONLY")
        if estimate.frame_id != frame_id:
            return self._stopped(objective, "FRAME_MISMATCH")
        if world is not None and objective.velocity_source is not VelocitySource.NAV2 and world.freshness_ns > self._config.max_world_freshness_ns:
            return self._stopped(objective, "WORLD_STALE")
        if objective.expiry_tick < objective.context.tick_id:
            return self._stopped(objective, "OBJECTIVE_EXPIRED")
        if objective.validity is not None:
            if not objective.validity.usable_at(objective.context):
                return self._stopped(objective, "OBJECTIVE_EXPIRED")
            if objective.validity.frame_id != frame_id:
                return self._stopped(objective, "FRAME_MISMATCH")
        if objective.kind is MotionObjectiveKind.STOP:
            return self._stopped(objective, objective.selection_reason)

        if objective.kind is MotionObjectiveKind.TRACK_TRAJECTORY:
            self._state = MotionRealizationStateCheckpoint()
            trajectory = objective.trajectory
            if trajectory is None or trajectory.collision:
                return self._stopped(objective, "TRAJECTORY_INVALID")
            # Rollout samples already define the selected geometric path. The
            # first sample lies on the same line/circle as its start pose.
            sample = trajectory.samples[0]
            requested_v_mps, requested_omega_rad_s = self._track_path(
                trajectory.v_mps, trajectory.omega_rad_s,
                Waypoint(sample.x_m, sample.y_m, sample.yaw_rad), estimate,
            )
        elif objective.kind is MotionObjectiveKind.VELOCITY:
            target = objective.velocity_target
            if target is None:
                return self._stopped(objective, "VELOCITY_TARGET_MISSING")
            if abs(target.v_mps) <= 1e-12 and abs(target.omega_rad_s) <= 1e-12 and not objective.controlled_stop:
                return self._stopped(objective, "ZERO_VELOCITY")
            if objective.velocity_source is VelocitySource.NAV2:
                # Nav2's controller already closes path tracking. V3 retains
                # physical limits, wheel control and independent final safety.
                self._state = MotionRealizationStateCheckpoint()
                requested_v_mps, requested_omega_rad_s = target.v_mps, target.omega_rad_s
            else:
                reference = self._velocity_reference(target, estimate)
                requested_v_mps, requested_omega_rad_s = self._track_path(
                    target.v_mps, target.omega_rad_s, reference, estimate,
                    pivot_heading=True,
                )
        else:
            self._state = MotionRealizationStateCheckpoint()
            target = objective.target_waypoint
            if target is None:
                return self._stopped(objective, "WAYPOINT_MISSING")
            dx = target.x_m - estimate.x_m
            dy = target.y_m - estimate.y_m
            distance_m = math.hypot(dx, dy)
            if distance_m <= objective.constraints.goal_tolerance_m:
                if target.yaw_rad is None:
                    return self._arrived(objective)
                desired_heading = target.yaw_rad
                requested_v_mps = 0.0
            else:
                desired_heading = math.atan2(dy, dx)
                requested_v_mps = min(
                    self._config.cruise_v_mps,
                    self._config.distance_gain * distance_m,
                )
            heading_error = _wrapped_angle(desired_heading - estimate.yaw_rad)
            if (
                distance_m <= objective.constraints.goal_tolerance_m
                and abs(heading_error) <= objective.constraints.yaw_tolerance_rad
            ):
                return self._arrived(objective)
            requested_omega_rad_s = _clamp(
                self._config.heading_gain * heading_error,
                self._config.max_requested_omega_rad_s,
            )
            if distance_m <= objective.constraints.goal_tolerance_m:
                # Proportional terminal alignment must not disappear into the
                # calibrated wheel deadband before the yaw tolerance is met.
                # Keep both hard caps: an infeasible cap still projects to STOP.
                if min(self._config.max_requested_omega_rad_s,
                       objective.constraints.max_omega_rad_s) < self._config.wheel_limits.minimum_center_spin_rad_s:
                    return self._stopped(objective, "TERMINAL_YAW_UNREALIZABLE")
                requested_omega_rad_s = math.copysign(
                    min(self._config.max_requested_omega_rad_s, max(
                        abs(requested_omega_rad_s),
                        self._config.wheel_limits.minimum_center_spin_rad_s,
                    )), heading_error,
                )
            if abs(heading_error) >= self._config.heading_stop_threshold_rad:
                requested_v_mps = 0.0
            else:
                requested_v_mps *= max(0.0, math.cos(heading_error))

        if not (objective.kind is MotionObjectiveKind.VELOCITY
                and objective.velocity_source is VelocitySource.NAV2):
            requested_v_mps, requested_omega_rad_s = self._config.wheel_limits.constrain(
                requested_v_mps, requested_omega_rad_s,
                max_v_mps=objective.constraints.max_v_mps,
                max_omega_rad_s=objective.constraints.max_omega_rad_s,
            )
        # The wheel-aware Nav2 adapter has already projected its proposal.
        # Preserve it at L8; L9 owns the independent physical/mission envelope
        # and the sole executed acceleration ramp, including invalid proposals.
        proof = objective.geometry_proof
        if (proof is not None and proof.maneuver_bounds is not None
                and proof.usable_at(objective.context, objective.validity)):
            low_v, high_v, low_omega, high_omega = proof.maneuver_bounds
            requested_v_mps = min(high_v, max(low_v, requested_v_mps))
            requested_omega_rad_s = min(high_omega, max(low_omega, requested_omega_rad_s))
            # Projection can approach the calibrated deadband. Reapply the
            # physical envelope; L9 independently checks the resulting ramp.
            requested_v_mps, requested_omega_rad_s = self._config.wheel_limits.constrain(
                requested_v_mps, requested_omega_rad_s,
                max_v_mps=objective.constraints.max_v_mps,
                max_omega_rad_s=objective.constraints.max_omega_rad_s,
            )
        return MotionIntent(
            context=objective.context,
            requested_v_mps=requested_v_mps,
            requested_omega_rad_s=requested_omega_rad_s,
            horizon_ns=self._config.horizon_ns,
            constraints=objective.constraints,
            transition_allowed=objective.transition_allowed,
            localization_requirement=(
                LocalizationRequirement() if objective.validity is None else objective.validity.localization_requirement
            ),
            geometry_proof=objective.geometry_proof,
            motion_validity=objective.validity,
            approved_velocity=(VelocityTarget(objective.trajectory.v_mps, objective.trajectory.omega_rad_s)
                               if objective.trajectory is not None else None),
            geometry_required=(objective.validity is not None and (
                objective.kind is MotionObjectiveKind.TRACK_TRAJECTORY
                or (objective.kind is MotionObjectiveKind.TRACK_PLAN and abs(requested_v_mps) > 1e-12))),
        )

    def _velocity_reference(self, target: VelocityTarget, estimate: RobotEstimate) -> Waypoint:
        state = self._state
        continuity = classify_control_continuity(
            state.last_context, estimate.context, self._config.max_control_gap_ns,
        )
        elapsed_ns = 0 if continuity.elapsed_ns is None else continuity.elapsed_ns
        if (
            continuity.state is not ControlContinuityState.CONTINUOUS
            or state.frame_id != estimate.frame_id or state.velocity_target != target
        ):
            reference = Waypoint(estimate.x_m, estimate.y_m, estimate.yaw_rad)
        else:
            reference = state.reference
            assert reference is not None and reference.yaw_rad is not None
            if abs(target.v_mps) <= 1e-12:
                # A pivot has no spatial tangent. Bound its phase error so a
                # constrained/stalled turn cannot accumulate an unbounded goal.
                yaw = reference.yaw_rad + target.omega_rad_s * elapsed_ns / 1e9
                error = _clamp(_wrapped_angle(yaw - estimate.yaw_rad),
                               self._config.heading_stop_threshold_rad)
                reference = Waypoint(reference.x_m, reference.y_m,
                                     _wrapped_angle(estimate.yaw_rad + error))
        self._state = MotionRealizationStateCheckpoint(
            estimate.context, estimate.frame_id, target, reference,
        )
        return reference

    def _track_path(
        self, v_mps: float, omega_rad_s: float, reference: Waypoint,
        estimate: RobotEstimate, *, pivot_heading: bool = False,
    ) -> tuple[float, float]:
        if abs(v_mps) <= 1e-12 and abs(omega_rad_s) <= 1e-12:
            return 0.0, 0.0
        assert reference.yaw_rad is not None
        heading = reference.yaw_rad
        if abs(v_mps) > 1e-12:
            curvature = omega_rad_s / v_mps
            x_m, y_m = reference.x_m, reference.y_m
            if abs(curvature) > 1e-6:
                center_x = x_m - math.sin(heading) / curvature
                center_y = y_m + math.cos(heading) / curvature
                rx, ry = estimate.x_m - center_x, estimate.y_m - center_y
                if math.hypot(rx, ry) > 1e-9:
                    heading = math.atan2(curvature * rx, -curvature * ry)
                x_m = center_x + math.sin(heading) / curvature
                y_m = center_y - math.cos(heading) / curvature
            lateral_error = (-math.sin(heading) * (x_m - estimate.x_m)
                             + math.cos(heading) * (y_m - estimate.y_m))
            heading += math.atan(self._config.cross_track_gain * lateral_error
                                 * math.copysign(1.0, v_mps))
            heading_error = _wrapped_angle(heading - estimate.yaw_rad)
        else:
            heading_error = _wrapped_angle(heading - estimate.yaw_rad) if pivot_heading else 0.0
        correction = _clamp(
            self._config.heading_gain * heading_error
            + self._config.angular_velocity_gain * (omega_rad_s - estimate.omega_rad_s),
            self._config.max_tracking_correction_rad_s,
        )
        wheels = self._config.wheel_limits.wheels(v_mps, omega_rad_s)
        if (abs(v_mps) > 1e-12 and abs(omega_rad_s) > 1e-12
                and (wheels[0] * wheels[1] < 0.0 or min(abs(w) for w in wheels) <= 1e-12)):
            # Preserve one-wheel and counter-rotating tight circles. An
            # independent omega correction would silently turn it into an
            # infeasible small counter-rotation and lose the maneuver in L9.
            scale = max(0.0, min(1.0, (omega_rad_s + correction) / omega_rad_s))
            if scale > 0.0:
                moving_min = min(abs(w) for w in wheels if abs(w) > 1e-12)
                scale = max(scale, min(1.0, self._config.wheel_limits.minimum_mps / moving_min))
            return v_mps * scale, omega_rad_s * scale
        # Spatial tracking does not integrate distance against wall time: a
        # speed/acceleration limit cannot leave a runaway position reference.
        linear = v_mps * max(0.0, math.cos(heading_error))
        if abs(v_mps) >= self._config.wheel_limits.minimum_mps:
            if abs(heading_error) >= self._config.heading_stop_threshold_rad:
                linear = 0.0
            else:
                linear = math.copysign(max(self._config.wheel_limits.minimum_mps, abs(linear)), v_mps)
        return (
            linear,
            _clamp(omega_rad_s + correction, self._config.max_requested_omega_rad_s),
        )

    def _stopped(self, objective: MotionObjective, reason: str) -> MotionIntent:
        self._state = MotionRealizationStateCheckpoint()
        return MotionIntent(
            context=objective.context,
            requested_v_mps=0.0,
            requested_omega_rad_s=0.0,
            horizon_ns=0,
            constraints=objective.constraints,
            stop_reason=reason,
        )

    def _arrived(self, objective: MotionObjective) -> MotionIntent:
        # Reaching an active guidance point is an ordinary zero target. L9 owns
        # bounded deceleration across every objective kind; revocation is STOP.
        self._state = MotionRealizationStateCheckpoint()
        return MotionIntent(objective.context, 0.0, 0.0,
                            self._config.horizon_ns, objective.constraints,
                            transition_allowed=objective.transition_allowed,
                            geometry_proof=objective.geometry_proof,
                            motion_validity=objective.validity,
                            geometry_required=objective.geometry_proof is not None)


def realize_stop(
    objective: MotionObjective,
    estimate: RobotEstimate,
    world: WorldSnapshot,
) -> MotionIntent:
    return MotionIntent(
        context=objective.context,
        requested_v_mps=0.0,
        requested_omega_rad_s=0.0,
        horizon_ns=0,
        constraints=objective.constraints,
        stop_reason="STOP_ONLY_SLICE",
    )


def _wrapped_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def _clamp(value: float, limit: float) -> float:
    return min(limit, max(-limit, value))


__all__ = ["MotionRealizationConfig", "MotionRealizationStateCheckpoint", "MotionRealizer", "realize_stop"]
