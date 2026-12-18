"""Fail-closed L12 safety decision and the sole final motor-write capability."""

from __future__ import annotations

import math
from dataclasses import dataclass

from r2b4_motion.contracts import (
    ActuatorRequest,
    DeviceHealth,
    DeviceHealthState,
    DeviceSample,
    FinalActuation,
    LifecycleState,
    SafetyDecision,
    TickContext,
    WheelVelocitySetpoint,
)
from r2b4_motion.device_health_policy import critical_device_health_view
from r2b4_motion.contracts.lidar import LidarCoveragePolicy
from r2b4_motion.ports import MotorWriter


class MotorWriteError(RuntimeError):
    """Raised after the single atomic writer call failed."""

    def __init__(self, message: str, attempted_actuation: FinalActuation) -> None:
        super().__init__(message)
        self.attempted_actuation = attempted_actuation


@dataclass(frozen=True, slots=True)
class LidarSafetyConfig:
    """One source identity and the direct L1-to-L12 clearance gate."""

    device_id: str
    minimum_clearance_m: float
    maximum_sample_age_ns: int
    movement_epsilon: float
    clearance_basis: str = "LIDAR_ORIGIN"
    # None preserves historical captures and the frozen Python-driver baseline.
    # SDK production resolves this explicitly; missing typed evidence then stops.
    directional_policy: LidarCoveragePolicy | None = None

    def __post_init__(self) -> None:
        if self.directional_policy is not None and not isinstance(self.directional_policy, LidarCoveragePolicy):
            raise ValueError("directional_policy must be LidarCoveragePolicy or None")
        if not isinstance(self.device_id, str) or not self.device_id.strip():
            raise ValueError("device_id must be a non-empty string")
        if self.clearance_basis not in {"LIDAR_ORIGIN", "BODY_OUTLINE"}:
            raise ValueError("invalid clearance_basis")
        for value, name in (
            (self.minimum_clearance_m, "minimum_clearance_m"),
            (self.movement_epsilon, "movement_epsilon"),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be finite and positive")
        if (
            not isinstance(self.maximum_sample_age_ns, int)
            or isinstance(self.maximum_sample_age_ns, bool)
            or self.maximum_sample_age_ns <= 0
        ):
            raise ValueError("maximum_sample_age_ns must be a positive integer")


@dataclass(frozen=True, slots=True)
class FinalSafetyStateCheckpoint:
    fault_latched: bool


class FinalSafetyGate:
    """Own the fault latch, final decision, and only normal motor writer."""

    def __init__(
        self,
        writer: MotorWriter,
        lidar: LidarSafetyConfig | None = None,
        critical_device_ids: frozenset[str] | None = None,
        *, servo_targets: bool = False,
    ) -> None:
        if lidar is not None and not isinstance(lidar, LidarSafetyConfig):
            raise TypeError("lidar must be LidarSafetyConfig or None")
        if critical_device_ids is not None:
            if not isinstance(critical_device_ids, frozenset):
                raise TypeError("critical_device_ids must be frozenset[str] or None")
            if not critical_device_ids:
                raise ValueError("critical_device_ids cannot be empty")
            if any(
                not isinstance(device_id, str) or not device_id.strip()
                for device_id in critical_device_ids
            ):
                raise ValueError("critical_device_ids must contain non-empty strings")
        if type(servo_targets) is not bool:
            raise TypeError("servo_targets must be bool")
        self._servo_targets = servo_targets
        self._writer = writer
        self._lidar = lidar
        self._critical_device_ids = critical_device_ids
        self._fault_latched = False

    @property
    def fault_latched(self) -> bool:
        return self._fault_latched

    def checkpoint(self) -> FinalSafetyStateCheckpoint:
        return FinalSafetyStateCheckpoint(self._fault_latched)

    def restore(self, checkpoint: FinalSafetyStateCheckpoint) -> None:
        if not isinstance(checkpoint, FinalSafetyStateCheckpoint):
            raise TypeError("checkpoint must be FinalSafetyStateCheckpoint")
        self._fault_latched = checkpoint.fault_latched

    def finalize(
        self,
        context: TickContext,
        request: ActuatorRequest | None,
        critical_health: tuple[DeviceHealth, ...],
        lifecycle: LifecycleState,
        upstream_fault: str | None,
        safety_samples: tuple[DeviceSample, ...] = (),
        wheel_setpoint: WheelVelocitySetpoint | None = None,
    ) -> FinalActuation:
        """Make one fail-closed decision and perform one atomic writer call."""

        health_view = critical_device_health_view(
            critical_health,
            self._critical_device_ids,
        )
        critical_health = health_view.critical_health
        missing_critical_health = bool(health_view.missing_device_ids)

        failed_device = next(
            (item for item in critical_health if item.state is DeviceHealthState.FAILED),
            None,
        )
        unknown_device = next(
            (item for item in critical_health if item.state is DeviceHealthState.UNKNOWN),
            None,
        )
        degraded_device = next(
            (item for item in critical_health if item.state is DeviceHealthState.DEGRADED),
            None,
        )

        if upstream_fault is not None:
            self._fault_latched = True
            command = self._stop(context, SafetyDecision.FAULT, upstream_fault)
        elif failed_device is not None:
            self._fault_latched = True
            command = self._stop(context, SafetyDecision.FAULT, "CRITICAL_DEVICE_FAILED")
        elif self._fault_latched:
            command = self._stop(context, SafetyDecision.FAULT, "FAULT_LATCHED")
        elif missing_critical_health:
            command = self._stop(
                context,
                SafetyDecision.STOP,
                "CRITICAL_DEVICE_HEALTH_MISSING",
            )
        elif unknown_device is not None:
            command = self._stop(context, SafetyDecision.STOP, "CRITICAL_DEVICE_UNKNOWN")
        elif degraded_device is not None:
            command = self._stop(context, SafetyDecision.STOP, "CRITICAL_DEVICE_DEGRADED")
        elif lifecycle is not LifecycleState.ACTIVE:
            command = self._stop(context, SafetyDecision.STOP, "NOT_ACTIVE")
        elif request is None:
            self._fault_latched = True
            command = self._stop(context, SafetyDecision.FAULT, "MISSING_ACTUATOR_REQUEST")
        elif request.context != context:
            self._fault_latched = True
            command = self._stop(context, SafetyDecision.FAULT, "REQUEST_CONTEXT_MISMATCH")
        elif request.motion_revoked:
            command = self._stop(context, SafetyDecision.STOP, "ACTUATION_REVOKED")
        elif (request.wheel_servo is not None) != self._servo_targets:
            self._fault_latched = True
            command = self._stop(context, SafetyDecision.FAULT, "ACTUATOR_MODE_MISMATCH")
        elif request.wheel_servo is not None and wheel_setpoint is not None and (
                wheel_setpoint.context != context or wheel_setpoint.motion_revoked
                or (not request.wheel_servo.arm_zero and (wheel_setpoint.left_mps, wheel_setpoint.right_mps)
                   != (request.wheel_servo.left_mps, request.wheel_servo.right_mps))
                or wheel_setpoint.motion_validity != request.wheel_servo.motion_validity
                or wheel_setpoint.velocity_transition_until_ns != request.wheel_servo.velocity_transition_until_ns):
            self._fault_latched = True
            command = self._stop(context, SafetyDecision.FAULT, "SERVO_SETPOINT_MISMATCH")
        else:
            lidar_stop = self._lidar_stop(
                context,
                request,
                safety_samples,
                wheel_setpoint,
            )
            if lidar_stop is not None:
                decision, reason = lidar_stop
                if decision is SafetyDecision.FAULT:
                    self._fault_latched = True
                command = self._stop(context, decision, reason)
            else:
                command = FinalActuation(
                    context=context,
                    left_output=request.left_normalized,
                    right_output=request.right_normalized,
                    enabled=True,
                    safety_decision=SafetyDecision.ALLOW,
                    latch_state="CLEAR",
                    wheel_servo=request.wheel_servo,
                )

        try:
            self._writer.write(command)
        except Exception as exc:
            self._fault_latched = True
            raise MotorWriteError(
                "the single final motor write failed",
                command,
            ) from exc
        return command

    def _lidar_stop(
        self,
        context: TickContext,
        request: ActuatorRequest,
        samples: tuple[DeviceSample, ...],
        wheel_setpoint: WheelVelocitySetpoint | None,
    ) -> tuple[SafetyDecision, str] | None:
        config = self._lidar
        servo = request.wheel_servo
        left = request.left_normalized if servo is None else servo.left_mps
        right = request.right_normalized if servo is None else servo.right_mps
        if servo is not None and servo.arm_zero and wheel_setpoint is not None:
            # ARM prepares this exact upstream motion request. Its temporary
            # zero output must not bypass the sensors that would forbid that
            # motion, repeatedly clear STOP, and consume the remaining lease.
            left, right = wheel_setpoint.left_mps, wheel_setpoint.right_mps
        epsilon = 0.0 if servo is not None else (config.movement_epsilon if config else 0.0)
        if config is None or (abs(left) <= epsilon and abs(right) <= epsilon):
            return None
        matches = tuple(
            sample
            for sample in samples
            if sample.device_id == config.device_id
            and sample.kind == "lidar_safety_clearance"
        )
        if len(matches) != 1:
            return SafetyDecision.STOP, "LIDAR_SAFETY_MISSING"
        sample = matches[0]
        fields = {field.key: field.value for field in sample.values}
        try:
            if fields.get("clearance_basis", "LIDAR_ORIGIN") != config.clearance_basis:
                raise ValueError("LiDAR clearance basis mismatch")
            # Canonical safety freshness belongs to the final decision time.
            # In the multi-rate live path the same immutable LiDAR snapshot may be
            # reused by a later control tick, so a source-read-time age field is
            # expected to differ from the age at this L12 decision.
            age_ns = max(0, context.monotonic_ns - sample.captured_monotonic_ns)
            declared_age_ns = fields["age_ns"]
            if (
                not isinstance(declared_age_ns, int)
                or isinstance(declared_age_ns, bool)
                or declared_age_ns < 0
            ):
                raise ValueError("invalid declared age")
            if sample.sequence <= 0:
                raise ValueError("invalid scan lineage")
            evidence = sample.lidar_safety
            if evidence is None and config.directional_policy is not None:
                return SafetyDecision.STOP, "LIDAR_SAFETY_EVIDENCE_MISSING"
            if evidence is not None:
                if (evidence.clearance_basis != config.clearance_basis
                        or (config.directional_policy is not None and evidence.policy != config.directional_policy)):
                    raise ValueError("directional safety policy/basis mismatch")
                if evidence.scan_end_ns > context.monotonic_ns:
                    return SafetyDecision.STOP, "LIDAR_SAFETY_TIME_INVALID"
            elif age_ns > config.maximum_sample_age_ns:
                return SafetyDecision.STOP, "LIDAR_SAFETY_STALE"
            if servo is not None:
                left_motion, right_motion = left, right
                if wheel_setpoint is not None and (wheel_setpoint.context != context
                        or (wheel_setpoint.left_mps, wheel_setpoint.right_mps) != (left_motion, right_motion)):
                    raise ValueError("servo and wheel context mismatch")
            elif wheel_setpoint is not None:
                if wheel_setpoint.context != context:
                    raise ValueError("wheel setpoint context mismatch")
                left_motion = wheel_setpoint.left_mps
                right_motion = wheel_setpoint.right_mps
            else:
                left_motion = request.left_normalized
                right_motion = request.right_normalized
            required: list[str] = []
            if left_motion > epsilon or right_motion > epsilon:
                required.append("front")
            if left_motion < -epsilon or right_motion < -epsilon:
                required.append("rear")
            yaw_component = right_motion - left_motion
            if (config.clearance_basis == "BODY_OUTLINE"
                    and abs(yaw_component) > epsilon):
                # An axle-offset rectangle sweeps corners on both sides and
                # at both ends during any turn, including forward arcs.
                required.extend(("front", "rear", "left", "right"))
            elif yaw_component > epsilon:
                required.append("left")
            elif yaw_component < -epsilon:
                required.append("right")
            for sector in dict.fromkeys(required):
                if evidence is not None:
                    directional = next(s for s in evidence.sectors if s.direction == sector)
                    oldest = evidence.oldest_possible_ns(directional)
                    if oldest is None:
                        return SafetyDecision.STOP, "LIDAR_SAFETY_TIME_UNBOUNDED"
                    if context.monotonic_ns - oldest > config.maximum_sample_age_ns:
                        return SafetyDecision.STOP, "LIDAR_SAFETY_STALE"
                    policy = config.directional_policy or LidarCoveragePolicy()
                    if (evidence.policy != policy
                            or directional.valid_sample_count < policy.minimum_valid_samples
                            or directional.maximum_angular_gap_deg > policy.maximum_angular_gap_deg):
                        return SafetyDecision.STOP, "LIDAR_SAFETY_COVERAGE_INSUFFICIENT"
                count = fields[f"{sector}_observation_count"]
                clearance = fields[f"{sector}_clearance_m"]
                if not isinstance(count, int) or isinstance(count, bool) or count <= 0:
                    return SafetyDecision.STOP, "LIDAR_SAFETY_UNOBSERVED"
                if (
                    isinstance(clearance, bool)
                    or not isinstance(clearance, (int, float))
                    or not math.isfinite(clearance)
                    or clearance < 0.0
                ):
                    raise ValueError("invalid clearance")
                if float(clearance) < config.minimum_clearance_m:
                    return SafetyDecision.STOP, "LIDAR_CLEARANCE_LOW"
        except (KeyError, TypeError, ValueError):
            return SafetyDecision.FAULT, "LIDAR_SAFETY_INVALID"
        return None

    @staticmethod
    def _stop(
        context: TickContext,
        decision: SafetyDecision,
        reason: str,
    ) -> FinalActuation:
        return FinalActuation(
            context=context,
            left_output=0.0,
            right_output=0.0,
            enabled=False,
            safety_decision=decision,
            latch_state="FAULT" if decision is SafetyDecision.FAULT else "STOPPED",
            reason=reason,
        )


__all__ = [
    "FinalSafetyGate",
    "FinalSafetyStateCheckpoint",
    "LidarSafetyConfig",
    "MotorWriteError",
]
