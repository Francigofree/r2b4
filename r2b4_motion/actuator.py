"""L11 wheel feed-forward/PI control and explicit zero-output path."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from r2b4_motion.wheel_motion import velocity_quality, validate_velocity_quality_band

from r2b4_motion.contracts import (
    ActuatorRequest,
    AdmittedFrame,
    DeviceHealthState,
    Observation,
    RejectionReason,
    TickContext,
    WheelVelocitySetpoint,
)
from r2b4_motion.contracts.temporal import (
    ControlContinuityState,
    bounded_deadline_ns,
    classify_control_continuity,
    deadline_reached,
)


WHEEL_FEEDBACK_KIND = "wheel_velocity"
WHEEL_SPEED_MAP_SCHEMA = "R2B4_WHEEL_SPEED_MAP_V2"
WHEEL_CURVE_NAMES = (
    "left_forward",
    "left_reverse",
    "right_forward",
    "right_reverse",
)
_FULL_TRUST_EPSILON = 1e-12


@dataclass(frozen=True, slots=True)
class WheelFeedbackEvidence:
    """Scalar source/admission/watchdog facts, including the first L11 fault.

    This is passive evidence, never feedback or motion authority. Native raw
    pulse/fit diagnostics remain on the existing sensor-debug capture path.
    """

    context: TickContext
    source_device_id: str | None
    source_sequence: int | None
    captured_monotonic_ns: int | None
    admission_state: str
    admission_source_sequence: int | None
    admission_reason: str | None
    measurement_stale: bool | None
    measurement_timing_valid: bool | None
    rejection_code: str | None
    left_target_mps: float
    right_target_mps: float
    left_last_accepted_edge_timestamp_ns: int | None
    right_last_accepted_edge_timestamp_ns: int | None
    left_last_accepted_edge_direction: int | None
    right_last_accepted_edge_direction: int | None
    left_estimation_timebase: str | None
    right_estimation_timebase: str | None
    left_measurement_trust: float | None
    right_measurement_trust: float | None
    left_velocity_feedback_ready: bool
    right_velocity_feedback_ready: bool
    left_motion_live: bool
    right_motion_live: bool
    left_direction_epoch_ns: int | None
    right_direction_epoch_ns: int | None
    left_uncertain_since_ns: int | None
    right_uncertain_since_ns: int | None
    feedback_uncertain_since_ns: int | None
    feedback_deadline_ns: int | None
    feedback_transition_until_ns: int | None
    error_type: str | None
    error_message: str | None
    notification_thread_alive: bool | None = None
    raw_left_pulse_count: int | None = None
    raw_right_pulse_count: int | None = None
    left_last_callback_received_ns: int | None = None
    right_last_callback_received_ns: int | None = None
    left_last_callback_latency_ns: int | None = None
    right_last_callback_latency_ns: int | None = None
    left_max_callback_latency_ns: int | None = None
    right_max_callback_latency_ns: int | None = None
    source_health_state: str | None = None
    source_health_reason: str | None = None


def _finite_float(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _mapping(value: object, name: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be a mapping")
    return value


@dataclass(frozen=True, slots=True)
class SpeedMapPoint:
    speed_mps: float
    normalized_output: float

    def __post_init__(self) -> None:
        speed = _finite_float(self.speed_mps, "speed_mps")
        output = _finite_float(self.normalized_output, "normalized_output")
        if speed <= 0.0:
            raise ValueError("speed_mps must be positive")
        if not 0.0 < output <= 1.0:
            raise ValueError("normalized_output must be in (0, 1]")


@dataclass(frozen=True, slots=True)
class WheelSpeedCurve:
    name: str
    points: tuple[SpeedMapPoint, ...]
    maintenance_output: float
    startup_output: float

    def __post_init__(self) -> None:
        if self.name not in WHEEL_CURVE_NAMES:
            raise ValueError(f"unknown wheel speed curve: {self.name}")
        if len(self.points) < 2:
            raise ValueError(f"{self.name} requires at least two points")
        if any(
            right.speed_mps <= left.speed_mps
            for left, right in zip(self.points, self.points[1:])
        ):
            raise ValueError(f"{self.name} speed points must increase")
        if any(
            right.normalized_output + 1e-9 < left.normalized_output
            for left, right in zip(self.points, self.points[1:])
        ):
            raise ValueError(f"{self.name} outputs must be monotonic")
        maintenance = _finite_float(self.maintenance_output, "maintenance_output")
        startup = _finite_float(self.startup_output, "startup_output")
        if not 0.0 < maintenance <= startup <= 1.0:
            raise ValueError(f"{self.name} thresholds are invalid")

    def interpolate(self, speed_mps: float) -> float:
        speed = abs(_finite_float(speed_mps, "target_mps"))
        if speed <= self.points[0].speed_mps:
            first = self.points[0]
            floor = min(self.maintenance_output, first.normalized_output)
            return float(
                floor
                + (first.normalized_output - floor)
                * speed
                / first.speed_mps
            )
        if speed >= self.points[-1].speed_mps:
            return float(self.points[-1].normalized_output)
        for lower, upper in zip(self.points, self.points[1:]):
            if lower.speed_mps <= speed <= upper.speed_mps:
                ratio = (speed - lower.speed_mps) / (
                    upper.speed_mps - lower.speed_mps
                )
                return float(
                    lower.normalized_output
                    + ratio * (upper.normalized_output - lower.normalized_output)
                )
        raise RuntimeError("validated curve interpolation did not find an interval")


@dataclass(frozen=True, slots=True)
class WheelSpeedMap:
    """Validated immutable copy of the active four-curve calibration map."""

    schema: str
    map_state: str
    curves: tuple[WheelSpeedCurve, ...]
    # Calibration knots retain their measured domain; a zero operational floor
    # permits the existing below-first-knot extrapolation without inventing
    # new calibration points. Historical defaults are restored only by replay.
    minimum_continuous_speed_mps: float = 0.0

    def __post_init__(self) -> None:
        if self.schema != WHEEL_SPEED_MAP_SCHEMA:
            raise ValueError("wheel speed map schema is invalid")
        if self.map_state != "ACTIVE":
            raise ValueError("wheel speed map must be ACTIVE")
        names = tuple(curve.name for curve in self.curves)
        if len(names) != len(set(names)) or set(names) != set(WHEEL_CURVE_NAMES):
            raise ValueError("wheel speed map must contain each required curve once")
        minimum = _finite_float(
            self.minimum_continuous_speed_mps,
            "minimum_continuous_speed_mps",
        )
        if minimum < 0.0:
            raise ValueError("minimum_continuous_speed_mps must be nonnegative")

    @classmethod
    def from_mapping(cls, raw: Mapping[str, object]) -> "WheelSpeedMap":
        curves_raw = _mapping(raw.get("curves"), "curves")
        curves: list[WheelSpeedCurve] = []
        for name in WHEEL_CURVE_NAMES:
            curve_raw = _mapping(curves_raw.get(name), name)
            point_rows = curve_raw.get("points")
            if isinstance(point_rows, (str, bytes)) or not isinstance(
                point_rows,
                Sequence,
            ):
                raise ValueError(f"{name}.points must be a sequence")
            points = tuple(
                SpeedMapPoint(
                    _finite_float(
                        _mapping(row, f"{name}.point").get("speed_mps"),
                        "speed_mps",
                    ),
                    _finite_float(
                        _mapping(row, f"{name}.point").get("pwm"),
                        "pwm",
                    ),
                )
                for row in point_rows
            )
            curves.append(
                WheelSpeedCurve(
                    name=name,
                    points=points,
                    maintenance_output=_finite_float(
                        curve_raw.get("maintenance_pwm"),
                        "maintenance_pwm",
                    ),
                    startup_output=_finite_float(
                        curve_raw.get("startup_pwm"),
                        "startup_pwm",
                    ),
                )
            )
        return cls(
            schema=str(raw.get("schema", "")),
            map_state=str(raw.get("map_state", "")).strip().upper(),
            curves=tuple(curves),
            minimum_continuous_speed_mps=_finite_float(
                raw.get("minimum_continuous_speed_mps", 0.0),
                "minimum_continuous_speed_mps",
            ),
        )

    def lookup(self, side: str, target_mps: float) -> tuple[float, float]:
        target = _finite_float(target_mps, "target_mps")
        if side not in {"left", "right"}:
            raise ValueError("wheel side must be left or right")
        direction = "forward" if target >= 0.0 else "reverse"
        name = f"{side}_{direction}"
        curve = next(item for item in self.curves if item.name == name)
        if abs(target) <= 1e-9:
            return 0.0, float(curve.maintenance_output)
        output = math.copysign(curve.interpolate(target), target)
        return float(output), float(curve.maintenance_output)


@dataclass(frozen=True, slots=True)
class WheelPiConfig:
    kp: float
    ki: float
    integrator_limit: float
    max_normalized_output: float
    max_control_gap_ns: int
    max_feedback_uncertainty_ns: int
    max_feedback_age_ns: int
    minimum_reliable_speed_mps: float = 0.15
    velocity_unreliable_below_mps: float = 0.13

    def __post_init__(self) -> None:
        validate_velocity_quality_band(self.velocity_unreliable_below_mps, self.minimum_reliable_speed_mps)
        for name in ("kp", "ki", "integrator_limit", "max_normalized_output"):
            value = _finite_float(getattr(self, name), name)
            if value < 0.0:
                raise ValueError(f"{name} cannot be negative")
        if not 0.0 < self.max_normalized_output <= 1.0:
            raise ValueError("max_normalized_output must be in (0, 1]")
        for name in ("max_control_gap_ns", "max_feedback_uncertainty_ns", "max_feedback_age_ns"):
            value = getattr(self, name)
            if type(value) is not int or value <= 0:
                raise ValueError(f"{name} must be a positive integer")


@dataclass(frozen=True, slots=True)
class WheelActuatorStateCheckpoint:
    last_context: TickContext | None
    left_integral: float
    right_integral: float
    transient_stale_ticks: int = 0
    left_reference_mps: float = 0.0
    right_reference_mps: float = 0.0
    left_uncertain_since_ns: int | None = None
    right_uncertain_since_ns: int | None = None
    feedback_uncertain_since_ns: int | None = None
    last_feedback: Observation | None = None
    left_velocity_feedback_ready: bool = False
    right_velocity_feedback_ready: bool = False
    left_feedback_gain: float = 0.0
    right_feedback_gain: float = 0.0
    feedback_transition_until_ns: int | None = None
    left_motion_feedback_seen: bool | None = None
    right_motion_feedback_seen: bool | None = None
    left_motion_started_ns: int | None = None
    right_motion_started_ns: int | None = None
    left_requested_direction: int = 0
    right_requested_direction: int = 0
    left_direction_epoch_ns: int | None = None
    right_direction_epoch_ns: int | None = None


class _PIState:
    __slots__ = ("_integral", "_config", "_reference_mps", "_feedback_gain")

    def __init__(self, config: WheelPiConfig) -> None:
        self._config = config
        self._integral = 0.0
        self._reference_mps = 0.0
        self._feedback_gain = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._reference_mps = 0.0
        self._feedback_gain = 0.0

    def update(
        self,
        error: float,
        dt_s: float,
        feedforward: float,
        lower: float,
        upper: float,
        quality: float = 1.0,
    ) -> tuple[float, float]:
        # Smooth entry to the closed loop; uncertain-band evidence never
        # accumulates integral error. Loss of confidence reduces gain at once.
        self._feedback_gain = min(quality, self._feedback_gain + dt_s / 0.1)
        proportional = self._config.kp * error * self._feedback_gain
        limit = float(self._config.integrator_limit)
        candidate = max(-limit, min(limit, self._integral + (
            error * dt_s * self._feedback_gain if quality >= 1.0 else 0.0)))
        # Confidence gates the whole correction, including previously learned
        # integral bias. Keeping that bias at full strength in the weak-fit
        # band made the later PI reset an abrupt jump back to feed-forward.
        integral_gain = self._config.ki * self._feedback_gain
        raw = feedforward + proportional + integral_gain * candidate
        if not ((raw > upper and error > 0.0) or (raw < lower and error < 0.0)):
            self._integral = candidate
        return float(proportional), float(integral_gain * self._integral)


class WheelActuatorController:
    """Own PI state and gate it with per-wheel encoder evidence quality.

    Missing/partial velocity evidence is *not* treated as measured zero.  Any
    commanded wheel lacking control-grade feedback uses bounded speed-map
    feed-forward while encoder evidence reacquires. The other wheel retains
    its independently qualified PI feedback.
    Per-wheel timestamps remain diagnostic; one global monotonic uncertainty
    episode is the watchdog authority so alternating wheel targets cannot reset
    the safety budget. Continuous uncertainty beyond the configured bound raises
    an L11 error and therefore remains fail-closed at L12.

    A wheel whose target is exactly zero needs no velocity estimate.  This is
    what permits a deliberate one-wheel-stationary pivot without allowing a
    silent encoder to masquerade as a healthy stopped wheel under non-zero
    motion demand.
    """

    __slots__ = (
        "_config",
        "_last_context",
        "_left_pi",
        "_right_pi",
        "_speed_map",
        "_transient_stale_ticks",
        "_left_uncertain_since_ns",
        "_right_uncertain_since_ns",
        "_feedback_uncertain_since_ns",
        "_feedback_transition_until_ns",
        "_last_feedback",
        "_left_velocity_feedback_ready", "_right_velocity_feedback_ready",
        "_left_motion_feedback_seen", "_right_motion_feedback_seen",
        "_left_motion_started_ns", "_right_motion_started_ns",
        "_left_requested_direction", "_right_requested_direction",
        "_left_direction_epoch_ns", "_right_direction_epoch_ns",
        "_last_feedback_evidence",
        "_feedback_watchdog_deadline_ns",
    )

    def __init__(self, speed_map: WheelSpeedMap, config: WheelPiConfig) -> None:
        self._speed_map = speed_map
        self._config = config
        self._left_pi = _PIState(config)
        self._right_pi = _PIState(config)
        self._last_context: TickContext | None = None
        self._transient_stale_ticks = 0
        self._left_uncertain_since_ns: int | None = None
        self._right_uncertain_since_ns: int | None = None
        self._feedback_uncertain_since_ns: int | None = None
        self._feedback_transition_until_ns: int | None = None
        self._last_feedback: Observation | None = None
        self._left_velocity_feedback_ready = self._right_velocity_feedback_ready = False
        self._left_motion_feedback_seen = self._right_motion_feedback_seen = False
        self._left_motion_started_ns = self._right_motion_started_ns = None
        self._left_requested_direction = self._right_requested_direction = 0
        self._left_direction_epoch_ns = self._right_direction_epoch_ns = None
        self._last_feedback_evidence: WheelFeedbackEvidence | None = None
        self._feedback_watchdog_deadline_ns: int | None = None

    def reset(self) -> None:
        self._left_pi.reset()
        self._right_pi.reset()
        self._last_context = None
        self._transient_stale_ticks = 0
        self._left_uncertain_since_ns = None
        self._right_uncertain_since_ns = None
        self._feedback_uncertain_since_ns = None
        self._feedback_transition_until_ns = None
        self._last_feedback = None
        self._left_velocity_feedback_ready = self._right_velocity_feedback_ready = False
        self._left_motion_feedback_seen = self._right_motion_feedback_seen = False
        self._left_motion_started_ns = self._right_motion_started_ns = None
        self._left_requested_direction = self._right_requested_direction = 0
        self._left_direction_epoch_ns = self._right_direction_epoch_ns = None
        self._last_feedback_evidence = None
        self._feedback_watchdog_deadline_ns = None

    def checkpoint(self) -> WheelActuatorStateCheckpoint:
        return WheelActuatorStateCheckpoint(
            self._last_context,
            self._left_pi._integral,
            self._right_pi._integral,
            self._transient_stale_ticks,
            self._left_pi._reference_mps,
            self._right_pi._reference_mps,
            self._left_uncertain_since_ns,
            self._right_uncertain_since_ns,
            self._feedback_uncertain_since_ns,
            self._last_feedback,
            self._left_velocity_feedback_ready, self._right_velocity_feedback_ready,
            self._left_pi._feedback_gain, self._right_pi._feedback_gain,
            self._feedback_transition_until_ns,
            self._left_motion_feedback_seen, self._right_motion_feedback_seen,
            self._left_motion_started_ns, self._right_motion_started_ns,
            self._left_requested_direction, self._right_requested_direction,
            self._left_direction_epoch_ns, self._right_direction_epoch_ns,
        )

    def restore(self, checkpoint: WheelActuatorStateCheckpoint) -> None:
        if not isinstance(checkpoint, WheelActuatorStateCheckpoint):
            raise TypeError("checkpoint must be WheelActuatorStateCheckpoint")
        self._last_feedback_evidence = None
        self._feedback_watchdog_deadline_ns = None
        for value in (
            checkpoint.left_integral,
            checkpoint.right_integral,
            checkpoint.left_reference_mps,
            checkpoint.right_reference_mps,
        ):
            if not math.isfinite(value):
                raise ValueError("wheel actuator checkpoint values must be finite")
        if (
            type(checkpoint.transient_stale_ticks) is not int
            or checkpoint.transient_stale_ticks < 0
        ):
            raise ValueError("wheel actuator checkpoint stale ticks must be non-negative")
        for value, name in (
            (checkpoint.left_uncertain_since_ns, "left_uncertain_since_ns"),
            (checkpoint.right_uncertain_since_ns, "right_uncertain_since_ns"),
            (checkpoint.feedback_uncertain_since_ns, "feedback_uncertain_since_ns"),
            (checkpoint.feedback_transition_until_ns, "feedback_transition_until_ns"),
            (checkpoint.left_motion_started_ns, "left_motion_started_ns"),
            (checkpoint.right_motion_started_ns, "right_motion_started_ns"),
            (checkpoint.left_direction_epoch_ns, "left_direction_epoch_ns"),
            (checkpoint.right_direction_epoch_ns, "right_direction_epoch_ns"),
        ):
            if value is not None and (type(value) is not int or value < 0):
                raise ValueError(f"{name} must be non-negative integer or None")

        if checkpoint.last_feedback is not None and not isinstance(checkpoint.last_feedback, Observation):
            raise ValueError("invalid cached wheel feedback")
        self._last_feedback = checkpoint.last_feedback
        self._last_context = checkpoint.last_context
        self._left_pi._integral = checkpoint.left_integral
        self._right_pi._integral = checkpoint.right_integral
        self._left_pi._reference_mps = checkpoint.left_reference_mps
        self._right_pi._reference_mps = checkpoint.right_reference_mps
        self._transient_stale_ticks = checkpoint.transient_stale_ticks
        self._left_uncertain_since_ns = checkpoint.left_uncertain_since_ns
        self._right_uncertain_since_ns = checkpoint.right_uncertain_since_ns
        self._feedback_uncertain_since_ns = checkpoint.feedback_uncertain_since_ns
        self._feedback_transition_until_ns = checkpoint.feedback_transition_until_ns
        self._left_velocity_feedback_ready = checkpoint.left_velocity_feedback_ready
        self._right_velocity_feedback_ready = checkpoint.right_velocity_feedback_ready
        self._left_pi._feedback_gain = checkpoint.left_feedback_gain
        self._right_pi._feedback_gain = checkpoint.right_feedback_gain
        values = {} if checkpoint.last_feedback is None else {
            item.key: item.value for item in checkpoint.last_feedback.values
        }
        for side in ("left", "right"):
            direction = getattr(checkpoint, f"{side}_requested_direction")
            if type(direction) is not int or direction not in (-1, 0, 1):
                raise ValueError("invalid requested wheel direction")
            setattr(self, f"_{side}_requested_direction", direction)
            setattr(self, f"_{side}_direction_epoch_ns", getattr(checkpoint, f"{side}_direction_epoch_ns"))
            seen = getattr(checkpoint, f"{side}_motion_feedback_seen")
            if seen is None:
                # Older capture checkpoints predate this diagnostic state.
                seen = (checkpoint.last_context is not None
                        and values.get(f"{side}_estimation_timebase") == "GPIO_EDGE_HISTORY")
            if type(seen) is not bool:
                raise ValueError("wheel motion feedback state must be bool")
            setattr(self, f"_{side}_motion_feedback_seen", seen)
            setattr(self, f"_{side}_motion_started_ns", getattr(checkpoint, f"{side}_motion_started_ns"))

    @property
    def feedback_evidence(self) -> WheelFeedbackEvidence | None:
        return self._last_feedback_evidence

    def __call__(
        self,
        wheels: WheelVelocitySetpoint,
        frame: AdmittedFrame,
    ) -> ActuatorRequest:
        self._last_feedback_evidence = None
        previous_feedback = self._last_feedback
        error = None
        try:
            return self._evaluate(wheels, frame)
        except Exception as exc:
            error = exc
            raise
        finally:
            try:
                self._last_feedback_evidence = self._feedback_evidence(wheels, frame, error, previous_feedback)
            except Exception:
                # Passive evidence cannot replace the actuator result or the
                # original fail-closed exception with a diagnostic failure.
                self._last_feedback_evidence = None

    def _feedback_evidence(
        self,
        wheels: WheelVelocitySetpoint,
        frame: AdmittedFrame,
        error: Exception | None,
        previous_feedback: Observation | None,
    ) -> WheelFeedbackEvidence:
        feedback = self._last_feedback or previous_feedback
        values = {} if feedback is None else {item.key: item.value for item in feedback.values}
        source = None if feedback is None else feedback.source_device_id
        health = next((item for item in frame.device_health if item.device_id == source), None)
        rejected = next((item for item in frame.rejected if item.source_device_id == source), None)
        accepted = any(item.kind == WHEEL_FEEDBACK_KIND for item in frame.accepted)
        state = "ACCEPTED" if accepted else "MISSING" if feedback is None else "CACHED"
        if rejected is not None:
            state = rejected.reason.value

        def scalar(name: str, kind: type):
            value = values.get(name)
            if kind is float:
                return (float(value) if type(value) in (int, float) and math.isfinite(value) else None)
            return value if type(value) is kind else None

        started = self._feedback_uncertain_since_ns
        return WheelFeedbackEvidence(
            wheels.context, source,
            None if feedback is None else feedback.source_sequence,
            None if feedback is None else feedback.captured_monotonic_ns,
            state, (None if feedback is None else feedback.source_sequence)
            if rejected is None else rejected.source_sequence,
            None if rejected is None else rejected.reason.value,
            scalar("measurement_stale", bool), scalar("measurement_timing_valid", bool), scalar("rejection_code", str),
            wheels.left_mps, wheels.right_mps,
            scalar("left_last_accepted_edge_timestamp_ns", int),
            scalar("right_last_accepted_edge_timestamp_ns", int),
            scalar("left_last_accepted_edge_direction", int),
            scalar("right_last_accepted_edge_direction", int),
            scalar("left_estimation_timebase", str), scalar("right_estimation_timebase", str),
            scalar("left_measurement_trust", float), scalar("right_measurement_trust", float),
            self._left_velocity_feedback_ready, self._right_velocity_feedback_ready,
            abs(wheels.left_mps) > 1e-9 and self._fresh_signed_motion(
                values, "left", wheels.left_mps, wheels.context.monotonic_ns),
            abs(wheels.right_mps) > 1e-9 and self._fresh_signed_motion(
                values, "right", wheels.right_mps, wheels.context.monotonic_ns),
            self._left_direction_epoch_ns, self._right_direction_epoch_ns,
            self._left_uncertain_since_ns, self._right_uncertain_since_ns,
            started, None if started is None else self._feedback_watchdog_deadline_ns,
            self._feedback_transition_until_ns,
            None if error is None else type(error).__name__,
            None if error is None else str(error)[:256],
            scalar("notification_thread_alive", bool),
            scalar("raw_left_pulse_count", int), scalar("raw_right_pulse_count", int),
            scalar("left_last_callback_received_ns", int), scalar("right_last_callback_received_ns", int),
            scalar("left_last_callback_latency_ns", int), scalar("right_last_callback_latency_ns", int),
            scalar("left_max_callback_latency_ns", int), scalar("right_max_callback_latency_ns", int),
            None if health is None else health.state.value,
            None if health is None else health.reason,
        )

    def _evaluate(
        self,
        wheels: WheelVelocitySetpoint,
        frame: AdmittedFrame,
    ) -> ActuatorRequest:
        if frame.context != wheels.context:
            raise ValueError("L11 inputs must use the same tick context")
        fresh = tuple(item for item in frame.accepted if item.kind == WHEEL_FEEDBACK_KIND)
        if len(fresh) > 1:
            raise ValueError("L11 requires at most one new wheel observation")
        restarting = tuple(item for item in frame.device_health
            if item.state is DeviceHealthState.DEGRADED and item.reason == "ENCODER_RESTARTING"
            and (self._last_feedback is None or item.device_id == self._last_feedback.source_device_id))
        if restarting:
            if len(restarting) != 1 or fresh or any(
                item.source_device_id == restarting[0].device_id for item in frame.rejected
            ):
                raise ValueError("L11 restarting encoder must not publish feedback")
            # The edge supervisor owns a bounded recovery budget. Never use
            # pre-restart feedback or carry its PI/edge watchdog into a new
            # counter generation. L12 independently enforces physical STOP
            # from this same closed DEGRADED health; mission ownership stays L5.
            self.reset()
            return ActuatorRequest(wheels.context, 0.0, 0.0)
        if fresh:
            self._last_feedback = fresh[0]
        dt_s = self._control_dt_s(wheels.context)
        if dt_s == 0.0:
            self._left_pi.reset()
            self._right_pi.reset()

        if abs(wheels.left_mps) <= 1e-12 and abs(wheels.right_mps) <= 1e-12:
            if wheels.motion_revoked:
                feedback = self._last_feedback
                self.reset()
                self._last_feedback = feedback
            else:
                # An ordinary zero target during a reversal is not a new
                # actuation episode. Preserve the original uncertainty budget.
                self._left_pi.reset()
                self._right_pi.reset()
                self._last_context = wheels.context
                self._left_requested_direction = self._right_requested_direction = 0
            return ActuatorRequest(wheels.context, 0.0, 0.0)

        feedback = self._last_feedback
        if feedback is not None and any(
            item.source_device_id == feedback.source_device_id
            and item.reason is RejectionReason.STALE
            for item in frame.rejected
        ):
            return self._stale_hold(wheels.context)
        if feedback is None:
            raise ValueError("L11 requires exactly one admitted wheel_velocity observation")
        age_ns = wheels.context.monotonic_ns - feedback.captured_monotonic_ns
        if age_ns > self._config.max_feedback_age_ns:
            return self._stale_hold(wheels.context)
        if age_ns < 0:
            raise ValueError("L11 wheel feedback is stale or from the future")
        if not fresh:
            if feedback.source_device_id in frame.degraded_sources or any(
                item.source_device_id == feedback.source_device_id
                and item.reason is not RejectionReason.DUPLICATE
                for item in frame.rejected
            ):
                self._last_feedback = None
                raise ValueError("L11 cached feedback invalidated by source evidence")
            frame = replace(frame, accepted=frame.accepted + (feedback,))

        required_left = abs(wheels.left_mps) > 1e-9
        required_right = abs(wheels.right_mps) > 1e-9
        for side, required in (("left", required_left), ("right", required_right)):
            target = getattr(wheels, f"{side}_mps")
            direction = (1 if target > 0 else -1) if required else 0
            if direction != getattr(self, f"_{side}_requested_direction"):
                setattr(self, f"_{side}_direction_epoch_ns", wheels.context.monotonic_ns)
                setattr(self, f"_{side}_requested_direction", direction)
            if not required:
                setattr(self, f"_{side}_motion_started_ns", None)
            elif getattr(self, f"_{side}_motion_started_ns") is None:
                setattr(self, f"_{side}_motion_started_ns", wheels.context.monotonic_ns)
        left_measured, right_measured = self._wheel_feedback(
            frame,
            allow_transient_stale=True,
            required_left=required_left,
            required_right=required_right,
        )

        # Counter integrity/timebase above is independent of velocity-fit
        # reliability. Only a fully qualified velocity fit enters PI. Physical
        # signed-edge liveness independently permits feed-forward below it.
        feedback_values = {field.key: field.value for field in feedback.values}
        left_motion_live = required_left and self._fresh_signed_motion(
            feedback_values, "left", wheels.left_mps, wheels.context.monotonic_ns)
        right_motion_live = required_right and self._fresh_signed_motion(
            feedback_values, "right", wheels.right_mps, wheels.context.monotonic_ns)
        # Native scalar feedback cannot override missing or wrong-direction
        # physical edges. Legacy admitted frames lack the explicit edge fields.
        if "left_last_accepted_edge_timestamp_ns" in feedback_values and not left_motion_live:
            left_measured = None
        if "right_last_accepted_edge_timestamp_ns" in feedback_values and not right_motion_live:
            right_measured = None
        missing_edge_sides = tuple(
            side for side, required, measured in (
                ("left", required_left, left_measured),
                ("right", required_right, right_measured),
            ) if required and measured is None
        )
        missing_edge_feedback = bool(missing_edge_sides)
        for side, required, measured, motion_live in (
            ("left", required_left, left_measured, left_motion_live),
            ("right", required_right, right_measured, right_motion_live),
        ):
            if not required:
                setattr(self, f"_{side}_motion_feedback_seen", False)
            elif measured is not None or motion_live:
                setattr(self, f"_{side}_motion_feedback_seen", True)
        bounded_edge_reacquisition = (
            missing_edge_feedback
            and self._missing_feedback_is_bounded_edge_reacquisition(
                feedback_values,
                required_left=required_left,
                required_right=required_right,
                left_measured=left_measured,
                right_measured=right_measured,
                wheels=wheels,
            )
        )
        for side, measured, required in (("left", left_measured, required_left),
                                         ("right", right_measured, required_right)):
            quality = 0.0 if measured is None else velocity_quality(
                measured, self._config.minimum_reliable_speed_mps, self._config.velocity_unreliable_below_mps)
            ready = getattr(self, f"_{side}_velocity_feedback_ready")
            # The uncertainty band describes fit confidence, not partial PI
            # authority. Never apply proportional or learned integral bias
            # below the reliable floor, even if the wheel was previously ready.
            ready = required and quality >= 1.0
            setattr(self, f"_{side}_velocity_feedback_ready", ready)
        if required_left and not self._left_velocity_feedback_ready:
            left_measured = None
        if required_right and not self._right_velocity_feedback_ready:
            right_measured = None

        # A poor velocity fit is not missing motion evidence. Fresh, clean
        # signed edges allow calibrated feed-forward without a PI correction;
        # each wheel still has to prove liveness in the requested direction.
        left_uncertain = required_left and left_measured is None and not left_motion_live
        right_uncertain = required_right and right_measured is None and not right_motion_live

        for side, required, uncertain_side in (("left", required_left, left_uncertain),
                                               ("right", required_right, right_uncertain)):
            if required:
                setattr(self, f"_{side}_uncertain_since_ns", self._evidence_uncertainty_start(
                    getattr(self, f"_{side}_uncertain_since_ns"),
                    wheels.context.monotonic_ns, active=uncertain_side))

        uncertain = left_uncertain or right_uncertain
        # Once a wheel has proved motion, losing its accepted edges spends the
        # existing watchdog from that physical timestamp. A later snapshot or
        # the other wheel cannot start a second grace interval.
        lost_edge_ns = tuple(
            edge_ns for side, active, target in (
                ("left", left_uncertain, wheels.left_mps),
                ("right", right_uncertain, wheels.right_mps),
            )
            if active and getattr(self, f"_{side}_motion_feedback_seen")
            and type(edge_ns := feedback_values.get(f"{side}_last_accepted_edge_timestamp_ns")) is int
            and feedback_values.get(f"{side}_last_accepted_edge_direction", 0) * target > 0.0
            and edge_ns <= wheels.context.monotonic_ns
        )
        if lost_edge_ns:
            oldest_edge_ns = min(lost_edge_ns)
            if self._feedback_uncertain_since_ns is None:
                self._feedback_uncertain_since_ns = oldest_edge_ns
            else:
                self._feedback_uncertain_since_ns = min(self._feedback_uncertain_since_ns, oldest_edge_ns)
        transition_feedback_bounded = (
            not missing_edge_feedback or bounded_edge_reacquisition
        )
        feedback_reason = "VELOCITY_QUALITY"
        if feedback_values.get("measurement_stale") is True:
            feedback_reason = "STALE"
        elif not transition_feedback_bounded:
            feedback_reason = ";".join(
                ("MISSING_EDGE" if feedback_values.get(f"{side}_estimation_timebase") in (None, "TICK_SNAPSHOT")
                 else "UNQUALIFIED_EDGE_FIT") + f":{side}"
                for side in missing_edge_sides
            )
        if uncertain:
            # The measured wheel follows the command with delay. Keep the
            # original finite L9 deadline until feedback catches up; never
            # renew it when targets or planner proposals change. A partial,
            # clean GPIO edge fit is live reversal evidence, not a silent
            # encoder; it receives the same finite transition budget.
            if (
                self._feedback_transition_until_ns is None
                and transition_feedback_bounded
            ):
                self._feedback_transition_until_ns = wheels.velocity_transition_until_ns
            self._feedback_uncertain_since_ns = self._bounded_uncertainty_start(
                "feedback",
                self._feedback_uncertain_since_ns,
                wheels.context.monotonic_ns,
                transition_until_ns=(
                    self._feedback_transition_until_ns
                    if transition_feedback_bounded
                    else None
                ),
                reason=feedback_reason,
            )
            self._transient_stale_ticks += 1
            if (feedback_values.get("measurement_stale") is True or
                    (not transition_feedback_bounded and any(
                        getattr(self, f"_{side}_motion_feedback_seen")
                        for side in missing_edge_sides
                    ))):
                # A fresh acquisition with no motion evidence cannot authorize
                # feed-forward. Keep the existing non-renewable watchdog; do
                # not restart its budget when a weak fit becomes edge loss.
                # Initial clean standstill retains only the ordinary startup
                # budget so feed-forward can acquire its first physical edge.
                self._left_pi.reset()
                self._right_pi.reset()
                self._last_context = None
                return ActuatorRequest(wheels.context, 0.0, 0.0)
        else:
            self._transient_stale_ticks = 0
            if self._left_uncertain_since_ns is None and self._right_uncertain_since_ns is None:
                self._feedback_uncertain_since_ns = None
                self._feedback_transition_until_ns = None

        # Only the uncertain wheel loses PI state. Both wheels share the same
        # finite watchdog above; alternating uncertainty cannot renew it.
        left_output, left_saturated = self._controlled_wheel_output(
            side="left",
            reference_mps=wheels.left_mps,
            measured_mps=left_measured,
            dt_s=dt_s,
            pi=self._left_pi,
        )
        right_output, right_saturated = self._controlled_wheel_output(
            side="right",
            reference_mps=wheels.right_mps,
            measured_mps=right_measured,
            dt_s=dt_s,
            pi=self._right_pi,
        )
        self._last_context = wheels.context
        return ActuatorRequest(
            wheels.context,
            left_normalized=left_output,
            right_normalized=right_output,
            saturated=left_saturated or right_saturated,
        )

    @staticmethod
    def _evidence_uncertainty_start(
        started_ns: int | None,
        now_ns: int,
        *,
        active: bool,
    ) -> int | None:
        if not active:
            return None
        if started_ns is None:
            return now_ns
        if now_ns < started_ns:
            raise ValueError("L11 per-wheel feedback uncertainty time must be monotonic")
        return started_ns

    def _bounded_uncertainty_start(
        self,
        side: str,
        started_ns: int | None,
        now_ns: int,
        *, transition_until_ns: int | None = None,
        reason: str = "VELOCITY_QUALITY",
    ) -> int:
        deadline = bounded_deadline_ns(
            now_ns if started_ns is None else started_ns,
            self._config.max_feedback_uncertainty_ns,
            extension_until_ns=transition_until_ns,
        )
        if side == "feedback":
            # Record the exact checked deadline rather than reconstructing the
            # transition/edge qualification policy in the diagnostic path.
            self._feedback_watchdog_deadline_ns = deadline
        if started_ns is None:
            return now_ns
        if now_ns < started_ns:
            raise ValueError("L11 feedback uncertainty time must be monotonic")
        if deadline_reached(now_ns, deadline):
            if side == "feedback":
                raise ValueError(f"L11 feedback remained uncertain too long: {reason}")
            raise ValueError(f"L11 {side} wheel feedback remained uncertain too long")
        return started_ns

    def _control_dt_s(self, context: TickContext) -> float:
        continuity = classify_control_continuity(
            self._last_context, context, self._config.max_control_gap_ns,
        )
        if continuity.state is ControlContinuityState.FIRST:
            return 0.0
        if continuity.state is ControlContinuityState.NON_MONOTONIC:
            raise ValueError("L11 tick order must increase monotonically")
        if continuity.state is not ControlContinuityState.CONTINUOUS:
            return 0.0
        assert continuity.elapsed_ns is not None
        return float(continuity.elapsed_ns) / 1_000_000_000.0

    def _stale_hold(self, context: TickContext) -> ActuatorRequest:
        self._feedback_uncertain_since_ns = self._bounded_uncertainty_start(
            "feedback", self._feedback_uncertain_since_ns, context.monotonic_ns,
            reason="STALE",
        )
        self._transient_stale_ticks += 1
        self._left_pi.reset()
        self._right_pi.reset()
        self._last_context = None
        return ActuatorRequest(context, 0.0, 0.0)

    @staticmethod
    def _counter_diagnostics_are_clean(values: Mapping[str, object]) -> bool:
        return (
            values.get("left_counter_running", True) is True
            and values.get("right_counter_running", True) is True
            and values.get("left_read_error_delta", 0) in (0, None)
            and values.get("right_read_error_delta", 0) in (0, None)
            and values.get("left_invalid_alert_delta", 0) in (0, None)
            and values.get("right_invalid_alert_delta", 0) in (0, None)
        )

    @staticmethod
    def _transient_stale_feedback_is_bounded(values: Mapping[str, object]) -> bool:
        """Match only healthy-counter stale evidence during reacquisition."""

        return (
            values.get("measurement_stale") is True
            and values.get("measurement_timing_valid") is True
            and values.get("rejection_code") == "SAMPLE_INTERVAL_EXCEEDED"
            and values.get("trust") == 0.0
            and WheelActuatorController._counter_diagnostics_are_clean(values)
        )

    @staticmethod
    def _per_wheel_trust(values: Mapping[str, object], side: str) -> float:
        key = f"{side}_measurement_trust"
        if key in values:
            return _finite_float(values.get(key), key)
        if "trust" in values:
            return _finite_float(values.get("trust"), "trust")
        # Unit/fake frames predating encoder quality fields are treated as
        # already-admitted trusted test input. Production encoder samples carry
        # both global and per-wheel trust explicitly.
        return 1.0

    def _fresh_signed_motion(
        self, values: Mapping[str, object], side: str, target_mps: float, now_ns: int,
    ) -> bool:
        """Separate live rotation from the accuracy of its scalar speed fit.

        Only accepted GPIO edges renew this evidence. Snapshot publication,
        callbacks, rejected pulses and the other wheel cannot renew it.
        """
        native = f"{side}_last_accepted_edge_timestamp_ns" in values
        edge_ns = values.get(f"{side}_last_accepted_edge_timestamp_ns" if native
                             else f"{side}_estimation_end_edge_timestamp_ns")
        direction = values.get(f"{side}_last_accepted_edge_direction" if native
                               else f"{side}_estimation_pulse_delta")
        confirmed = values.get(f"{side}_confirmed_direction")
        started_ns = getattr(self, f"_{side}_motion_started_ns")
        direction_epoch_ns = getattr(self, f"_{side}_direction_epoch_ns")
        return (
            values.get("measurement_stale") is False
            and values.get("measurement_timing_valid") is True
            and values.get("rejection_code") in ("BASELINE", "NONE")
            and self._counter_diagnostics_are_clean(values)
            and values.get(f"{side}_counter_running") is True
            and type(edge_ns) is int
            # Acquisition freshness is checked separately. An accepted edge
            # keeps its own non-renewable liveness budget even as fresh
            # snapshots report that same physical edge.
            and 0 <= now_ns - edge_ns < self._config.max_feedback_uncertainty_ns
            and (not native or (started_ns is not None and edge_ns >= started_ns))
            and (not native or direction_epoch_ns is None or edge_ns >= direction_epoch_ns)
            and type(direction) is int and direction * target_mps > 0.0
            and type(confirmed) is int and confirmed in (-1, 1)
            and (direction == confirmed if native else direction * confirmed > 0)
        )

    def _missing_feedback_is_bounded_edge_reacquisition(
        self,
        values: Mapping[str, object],
        *,
        required_left: bool,
        required_right: bool,
        left_measured: float | None,
        right_measured: float | None,
        wheels: WheelVelocitySetpoint,
    ) -> bool:
        """Keep the original L9 startup/reversal deadline without renewing it.

        Initial standstill may wait for its first accepted edge during a proven
        L9 ramp. After motion has been seen, same-direction edge loss receives
        only the existing edge watchdog. Opposite physical direction may brake
        and reverse under L9, with each pause bounded by accepted edge time.
        """

        missing_sides = tuple(
            side
            for side, required, measured in (
                ("left", required_left, left_measured),
                ("right", required_right, right_measured),
            )
            if required and measured is None
        )
        if not missing_sides:
            return False
        if (
            values.get("measurement_stale") is not False
            or values.get("measurement_timing_valid") is not True
            or values.get("rejection_code") not in ("BASELINE", "NONE")
            or not self._counter_diagnostics_are_clean(values)
        ):
            return False

        for side in missing_sides:
            target = getattr(wheels, f"{side}_mps")
            now_ns = wheels.context.monotonic_ns
            if self._fresh_signed_motion(values, side, target, now_ns):
                continue
            native = f"{side}_last_accepted_edge_timestamp_ns" in values
            if native:
                edge_ns = values.get(f"{side}_last_accepted_edge_timestamp_ns")
                direction = values.get(f"{side}_last_accepted_edge_direction")
                started_ns = getattr(self, f"_{side}_motion_started_ns")
                deadline_ns = (self._feedback_transition_until_ns
                               if self._feedback_transition_until_ns is not None
                               else wheels.velocity_transition_until_ns)
                epoch_ns = getattr(self, f"_{side}_direction_epoch_ns")
                if (type(edge_ns) is int and 0 <= now_ns-edge_ns < self._config.max_feedback_uncertainty_ns
                        and type(direction) is int and direction in (-1, 1)
                        and direction == values.get(f"{side}_confirmed_direction")
                        and direction*target > 0.0
                        and epoch_ns is not None and edge_ns < epoch_ns):
                    # Restart/flip-back still needs a post-epoch edge. Finite
                    # feed-forward can obtain it; the old matching edge never
                    # closes or renews the shared uncertainty episode.
                    continue
                if (not getattr(self, f"_{side}_motion_feedback_seen")
                        and (edge_ns is None or (type(edge_ns) is int
                                                  and started_ns is not None and edge_ns < started_ns))):
                    if deadline_ns is not None and not deadline_reached(now_ns, deadline_ns):
                        continue
                    return False
                if (type(edge_ns) is int and 0 <= now_ns - edge_ns < self._config.max_feedback_uncertainty_ns
                        and type(direction) is int and direction in (-1, 1)
                        and direction == values.get(f"{side}_confirmed_direction")
                        and direction * target < 0.0):
                    # An above-floor reversal may have no L9 ramp deadline.
                    # The ordinary, non-renewable uncertainty watchdog below
                    # still bounds feed-forward until the new physical edge.
                    continue
                return False

            trust = self._per_wheel_trust(values, side)
            timebase = values.get(f"{side}_estimation_timebase")
            if 0.0 < trust < 1.0 and timebase == "GPIO_EDGE_HISTORY":
                continue

            # A fresh standstill fit preserves its newest accepted signed edge
            # as the start timestamp. last_a/callback receipt can also advance
            # on rejected or pending pulses and must never renew this window.
            edge_ns = values.get(f"{side}_estimation_start_edge_timestamp_ns")
            direction = values.get(f"{side}_confirmed_direction")
            transition_until_ns = self._feedback_transition_until_ns
            if (
                timebase != "TICK_SNAPSHOT"
                or values.get(f"{side}_counter_running") is not True
                or abs(target) >= self._config.velocity_unreliable_below_mps
                or type(direction) is not int or direction not in (-1, 1)
                or direction * target >= 0.0
                or type(edge_ns) is not int or not 0 <= edge_ns <= now_ns
                or transition_until_ns is None
                or deadline_reached(now_ns, min(
                    transition_until_ns,
                    edge_ns + self._config.max_feedback_uncertainty_ns,
                ))
            ):
                return False
        return True

    @staticmethod
    def _required_feedback_value(
        values: Mapping[str, object],
        side: str,
        *,
        required: bool,
    ) -> float | None:
        measured = _finite_float(values.get(f"{side}_mps"), f"{side}_mps")
        if not required:
            return measured

        trust = WheelActuatorController._per_wheel_trust(values, side)
        if not 0.0 <= trust <= 1.0:
            raise ValueError(f"{side} wheel measurement trust must be in [0, 1]")
        if trust < 1.0 - _FULL_TRUST_EPSILON:
            return None

        timebase_key = f"{side}_estimation_timebase"
        # Only enforce timebase when the production diagnostic field exists.
        # TICK_SNAPSHOT carries a no-edge zero placeholder, not measured
        # standstill or motion. It cannot enter PI under a nonzero demand.
        native = (timebase_key in values or f"raw_{side}_pulse_count" in values
                  or f"{side}_last_accepted_edge_timestamp_ns" in values)
        if native and values.get(timebase_key) != "GPIO_EDGE_HISTORY":
            return None
        return measured

    @staticmethod
    def _wheel_feedback(
        frame: AdmittedFrame,
        *,
        allow_transient_stale: bool = False,
        required_left: bool = True,
        required_right: bool = True,
    ) -> tuple[float | None, float | None]:
        matches = tuple(
            observation
            for observation in frame.accepted
            if observation.kind == WHEEL_FEEDBACK_KIND
        )
        if len(matches) != 1:
            raise ValueError(
                "L11 requires exactly one admitted wheel_velocity observation"
            )
        observation = matches[0]
        if observation.captured_monotonic_ns > frame.context.monotonic_ns:
            raise ValueError("L11 wheel feedback cannot be captured in the future")
        values = {field.key: field.value for field in observation.values}

        timing_valid = values.get("measurement_timing_valid", True)
        stale = values.get("measurement_stale", False)
        if type(timing_valid) is not bool or type(stale) is not bool:
            raise ValueError("L11 encoder timing flags must be bool")

        bounded_stale = (
            allow_transient_stale
            and WheelActuatorController._transient_stale_feedback_is_bounded(values)
        )
        if observation.source_device_id in frame.degraded_sources and not bounded_stale:
            raise ValueError("L11 wheel feedback source is degraded")
        if not timing_valid:
            raise ValueError("L11 wheel feedback timing is invalid")
        if stale and not bounded_stale:
            raise ValueError("L11 wheel feedback is stale")

        # Velocity-limit, callback-order and counter-read diagnostics are hard
        # errors because NativeEncoderSource marks them degraded. BASELINE is a
        # quality state, not a fake zero measurement.
        if bounded_stale:
            return (
                None if required_left else _finite_float(values.get("left_mps"), "left_mps"),
                None if required_right else _finite_float(values.get("right_mps"), "right_mps"),
            )

        left = WheelActuatorController._required_feedback_value(
            values,
            "left",
            required=required_left,
        )
        right = WheelActuatorController._required_feedback_value(
            values,
            "right",
            required=required_right,
        )
        return left, right

    def _feedforward_output(self, side: str, reference_mps: float) -> tuple[float, bool]:
        if abs(reference_mps) <= 1e-9:
            return 0.0, False
        feedforward, _ = self._speed_map.lookup(side, reference_mps)
        maximum = float(self._config.max_normalized_output)
        raw = max(-maximum, min(maximum, feedforward))
        return float(raw), abs(feedforward - raw) > 1e-12

    def _controlled_wheel_output(
        self,
        *,
        side: str,
        reference_mps: float,
        measured_mps: float | None,
        dt_s: float,
        pi: _PIState,
    ) -> tuple[float, bool]:
        if abs(reference_mps) <= 1e-9:
            pi.reset()
            return 0.0, False
        if measured_mps is None:
            pi.reset()
            return self._feedforward_output(side, reference_mps)
        return self._wheel_output(
            side=side,
            reference_mps=reference_mps,
            measured_mps=measured_mps,
            dt_s=dt_s,
            pi=pi,
        )

    def _wheel_output(
        self,
        *,
        side: str,
        reference_mps: float,
        measured_mps: float,
        dt_s: float,
        pi: _PIState,
    ) -> tuple[float, bool]:
        if abs(reference_mps) <= 1e-9:
            pi.reset()
            return 0.0, False
        if reference_mps * pi._reference_mps < 0.0:
            pi.reset()
        pi._reference_mps = reference_mps
        feedforward, _ = self._speed_map.lookup(side, reference_mps)
        error = float(reference_mps - measured_mps)
        maximum = float(self._config.max_normalized_output)
        lower, upper = (
            (0.0, maximum) if reference_mps > 0.0 else (-maximum, 0.0)
        )
        proportional, integral = pi.update(
            error,
            dt_s,
            feedforward,
            lower,
            upper,
            velocity_quality(measured_mps, self._config.minimum_reliable_speed_mps,
                             self._config.velocity_unreliable_below_mps),
        )
        raw_unclamped = feedforward + proportional + integral
        raw = max(lower, min(upper, raw_unclamped))
        saturated = abs(raw_unclamped - raw) > 1e-12
        return float(raw), saturated


def zero_actuator_request(
    wheels: WheelVelocitySetpoint,
    frame: AdmittedFrame,
) -> ActuatorRequest:
    """Preserve the explicit zero stage used by the STOP-only composition."""

    return ActuatorRequest(
        wheels.context,
        left_normalized=0.0,
        right_normalized=0.0,
    )


__all__ = [
    "SpeedMapPoint",
    "WHEEL_CURVE_NAMES",
    "WHEEL_FEEDBACK_KIND",
    "WHEEL_SPEED_MAP_SCHEMA",
    "WheelActuatorController",
    "WheelActuatorStateCheckpoint",
    "WheelFeedbackEvidence",
    "WheelPiConfig",
    "WheelSpeedCurve",
    "WheelSpeedMap",
    "zero_actuator_request",
]
