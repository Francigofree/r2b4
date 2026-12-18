"""Deterministic single-threaded orchestration for one V3 control tick."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Protocol, TypeVar

from .contracts.planner import PlannerInput
from .contracts.navigation import Nav2NavigationInput

from .contracts import (
    AcquisitionFrame,
    ActuatorRequest,
    AdmittedFrame,
    CommandRequest,
    ConstrainedMotion,
    DeviceHealth,
    DeviceSample,
    FinalActuation,
    LifecycleState,
    MissionIntent,
    MotionIntent,
    MotionObjective,
    NavigationPlan,
    RawDeviceBatch,
    RobotEstimate,
    TickContext,
    WheelVelocitySetpoint,
    WorldSnapshot,
)


LayerValue = (
    AcquisitionFrame
    | AdmittedFrame
    | RobotEstimate
    | WorldSnapshot
    | MissionIntent
    | NavigationPlan
    | MotionObjective
    | MotionIntent
    | ConstrainedMotion
    | WheelVelocitySetpoint
    | ActuatorRequest
    | FinalActuation
)

LAYER_ORDER = tuple(f"L{index}" for index in range(1, 13))
CORE_LAYER_ORDER = tuple(stage for stage in LAYER_ORDER if stage != "L4")


class FinalSafety(Protocol):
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
        """Make the L12 decision and perform the single final motor write."""


@dataclass(frozen=True, slots=True)
class PipelineLayers:
    acquisition: Callable[[RawDeviceBatch], AcquisitionFrame]
    admission: Callable[[AcquisitionFrame], AdmittedFrame]
    estimation: Callable[[AdmittedFrame], RobotEstimate]
    world_model: Callable[[AdmittedFrame, RobotEstimate], WorldSnapshot] | None
    command_mission: Callable[[CommandRequest], MissionIntent]
    navigation: Callable[[MissionIntent, RobotEstimate, WorldSnapshot], NavigationPlan]
    motion_selection: Callable[[NavigationPlan], MotionObjective]
    motion_realization: Callable[[MotionObjective, RobotEstimate, WorldSnapshot], MotionIntent]
    constraints: Callable[[MotionIntent, RobotEstimate], ConstrainedMotion]
    chassis_control: Callable[[ConstrainedMotion], WheelVelocitySetpoint]
    actuator_control: Callable[[WheelVelocitySetpoint, AdmittedFrame], ActuatorRequest]
    final_safety: FinalSafety
    navigation_with_completion: Callable[[MissionIntent, RobotEstimate, WorldSnapshot, PlannerInput | None], NavigationPlan] | None = None
    navigation_with_nav2: Callable[[MissionIntent, RobotEstimate, WorldSnapshot, Nav2NavigationInput | None], NavigationPlan] | None = None


@dataclass(frozen=True, slots=True)
class TickInputs:
    context: TickContext
    raw_devices: RawDeviceBatch
    command: CommandRequest
    lifecycle: LifecycleState
    planner_input: PlannerInput | None = None
    navigation_input: Nav2NavigationInput | None = None

    def __post_init__(self) -> None:
        if self.navigation_input is not None and (not isinstance(self.navigation_input, Nav2NavigationInput) or self.navigation_input.context != self.context):
            raise ValueError("navigation input must use the tick context")
        if self.planner_input is not None and (not isinstance(self.planner_input, PlannerInput) or self.planner_input.context != self.context):
            raise ValueError("planner input must use the tick context")
        if self.raw_devices.context != self.context:
            raise ValueError("raw device input must use the tick context")
        if self.command.context != self.context:
            raise ValueError("command input must use the tick context")


@dataclass(frozen=True, slots=True)
class LayerRecord:
    layer: str
    output: LayerValue


@dataclass(frozen=True, slots=True)
class TickTrace:
    context: TickContext
    layers: tuple[LayerRecord, ...]
    fault_layer: str | None = None
    # Explicit stage boundary; None decodes historical contiguous V3 traces.
    stage_order: tuple[str, ...] | None = None


@dataclass(frozen=True, slots=True)
class TickResult:
    final_actuation: FinalActuation
    trace: TickTrace


@dataclass(frozen=True, slots=True)
class LayerFaultEvidence:
    """Bounded diagnostic detail for one caught L1-L11 exception."""

    context: TickContext
    layer: str
    error_type: str
    message: str

    def __post_init__(self) -> None:
        if not isinstance(self.context, TickContext):
            raise TypeError("LayerFaultEvidence.context must be TickContext")
        if self.layer not in LAYER_ORDER[:-1]:
            raise ValueError("LayerFaultEvidence.layer must be L1-L11")
        if not isinstance(self.error_type, str) or not self.error_type.strip():
            raise ValueError("LayerFaultEvidence.error_type must be non-empty")
        if not isinstance(self.message, str):
            raise TypeError("LayerFaultEvidence.message must be str")
        if len(self.message) > 256:
            raise ValueError("LayerFaultEvidence.message must be bounded to 256 characters")


class TickExecutionError(RuntimeError):
    """The L12 stage could not safely finish its single commit."""

    def __init__(
        self,
        message: str,
        *,
        context: TickContext | None = None,
        attempted_actuation: FinalActuation | None = None,
    ) -> None:
        super().__init__(message)
        self.context = context
        self.attempted_actuation = attempted_actuation
        self.capture_record: object | None = None


_T = TypeVar("_T", bound=LayerValue)


class TickEngine:
    """Call each layer once, in order, from one closed input snapshot."""

    def __init__(self, layers: PipelineLayers) -> None:
        self._layers = layers
        self._stage_order = LAYER_ORDER if layers.world_model is not None else CORE_LAYER_ORDER
        self._last_context: TickContext | None = None
        self._last_fault_evidence: LayerFaultEvidence | None = None
        self._timing_observer: Callable[[str, int], None] | None = None

    @property
    def fault_evidence(self) -> tuple[LayerFaultEvidence, ...]:
        """Expose bounded detail for the last caught L1-L11 exception only."""

        value = self._last_fault_evidence
        return () if value is None else (value,)

    def set_timing_observer(
        self, observer: Callable[[str, int], None] | None
    ) -> None:
        """Install passive per-layer elapsed-time observation.

        The observer is diagnostic only. If it fails during a tick, timing is
        disabled so diagnostics can never change control or safety behavior.
        """

        if observer is not None and not callable(observer):
            raise TypeError("timing observer must be callable or None")
        self._timing_observer = observer

    def _observe_timing(self, name: str, duration_ns: int) -> None:
        observer = self._timing_observer
        if observer is None:
            return
        try:
            observer(name, max(0, int(duration_ns)))
        except Exception:
            # Diagnostic failure must never affect L1-L12 behavior.
            self._timing_observer = None

    def checkpoint(self) -> TickContext | None:
        return self._last_context

    def restore(self, last_context: TickContext | None) -> None:
        if last_context is not None and not isinstance(last_context, TickContext):
            raise TypeError("last_context must be TickContext or None")
        self._last_context = last_context

    def run_tick(self, inputs: TickInputs) -> TickResult:
        self._last_fault_evidence = None
        records: list[LayerRecord] = []
        request: ActuatorRequest | None = None
        fault_layer: str | None = None
        upstream_fault: str | None = self._tick_order_fault(inputs.context)
        safety_samples: tuple[DeviceSample, ...] = ()
        wheel_setpoint: WheelVelocitySetpoint | None = None

        try:
            if upstream_fault is None:
                acquisition = self._evaluate(
                    records,
                    "L1",
                    AcquisitionFrame,
                    inputs.context,
                    self._layers.acquisition,
                    inputs.raw_devices,
                )
                safety_samples = acquisition.samples
                admitted = self._evaluate(
                    records,
                    "L2",
                    AdmittedFrame,
                    inputs.context,
                    self._layers.admission,
                    acquisition,
                )
                estimate = self._evaluate(
                    records,
                    "L3",
                    RobotEstimate,
                    inputs.context,
                    self._layers.estimation,
                    admitted,
                )
                world = None
                if self._layers.world_model is not None:
                    world = self._evaluate(
                        records, "L4", WorldSnapshot, inputs.context,
                        self._layers.world_model, admitted, estimate,
                    )
                mission = self._evaluate(
                    records,
                    "L5",
                    MissionIntent,
                    inputs.context,
                    self._layers.command_mission,
                    inputs.command,
                )
                navigation = self._evaluate(
                    records,
                    "L6",
                    NavigationPlan,
                    inputs.context,
                    self._layers.navigation_with_nav2 or self._layers.navigation_with_completion or self._layers.navigation,
                    mission,
                    estimate,
                    *((world,) if world is not None else ()),
                    *((inputs.navigation_input,) if self._layers.navigation_with_nav2 else
                      (inputs.planner_input,) if self._layers.navigation_with_completion else ()),
                )
                objective = self._evaluate(
                    records,
                    "L7",
                    MotionObjective,
                    inputs.context,
                    self._layers.motion_selection,
                    navigation,
                )
                motion = self._evaluate(
                    records,
                    "L8",
                    MotionIntent,
                    inputs.context,
                    self._layers.motion_realization,
                    objective,
                    estimate,
                    *((world,) if world is not None else ()),
                )
                constrained = self._evaluate(
                    records,
                    "L9",
                    ConstrainedMotion,
                    inputs.context,
                    self._layers.constraints,
                    motion,
                    estimate,
                )
                wheels = self._evaluate(
                    records,
                    "L10",
                    WheelVelocitySetpoint,
                    inputs.context,
                    self._layers.chassis_control,
                    constrained,
                )
                wheel_setpoint = wheels
                request = self._evaluate(
                    records,
                    "L11",
                    ActuatorRequest,
                    inputs.context,
                    self._layers.actuator_control,
                    wheels,
                    admitted,
                )
        except Exception as exc:
            fault_layer = self._next_layer_name(records)
            upstream_fault = f"{fault_layer}_ERROR"
            self._last_fault_evidence = LayerFaultEvidence(
                context=inputs.context,
                layer=fault_layer,
                error_type=type(exc).__name__,
                message=str(exc)[:256],
            )

        if upstream_fault == "INVALID_TICK_ORDER":
            fault_layer = "TickEngine"

        return self._finalize_tick(
            context=inputs.context,
            request=request,
            critical_health=inputs.raw_devices.device_health,
            lifecycle=inputs.lifecycle,
            upstream_fault=upstream_fault,
            safety_samples=safety_samples,
            wheel_setpoint=wheel_setpoint,
            records=records,
            fault_layer=fault_layer,
        )

    def run_fault_tick(
        self,
        context: TickContext,
        lifecycle: LifecycleState,
        reason: str,
        fault_layer: str,
        critical_health: tuple[DeviceHealth, ...] = (),
    ) -> TickResult:
        """Commit the one L12 fail-closed decision when input closure failed."""

        self._last_fault_evidence = None
        order_fault = self._tick_order_fault(context)
        if order_fault is not None:
            reason = order_fault
            fault_layer = "TickEngine"
        return self._finalize_tick(
            context=context,
            request=None,
            critical_health=critical_health,
            lifecycle=lifecycle,
            upstream_fault=reason,
            safety_samples=(),
            wheel_setpoint=None,
            records=[],
            fault_layer=fault_layer,
        )

    def _finalize_tick(
        self,
        *,
        context: TickContext,
        request: ActuatorRequest | None,
        critical_health: tuple[DeviceHealth, ...],
        lifecycle: LifecycleState,
        upstream_fault: str | None,
        safety_samples: tuple[DeviceSample, ...],
        wheel_setpoint: WheelVelocitySetpoint | None,
        records: list[LayerRecord],
        fault_layer: str | None,
    ) -> TickResult:
        timing_started_ns = (
            time.perf_counter_ns() if self._timing_observer is not None else None
        )
        cpu_started_ns = time.thread_time_ns() if timing_started_ns is not None else None
        try:
            try:
                final = self._layers.final_safety.finalize(
                    context,
                    request,
                    critical_health,
                    lifecycle,
                    upstream_fault,
                    safety_samples,
                    wheel_setpoint,
                )
            except Exception as exc:
                attempted = getattr(exc, "attempted_actuation", None)
                if not isinstance(attempted, FinalActuation):
                    attempted = None
                raise TickExecutionError(
                    "L12 final safety could not complete",
                    context=context,
                    attempted_actuation=attempted,
                ) from exc
            if not isinstance(final, FinalActuation) or final.context != context:
                raise TickExecutionError(
                    "L12 returned an invalid final contract",
                    context=context,
                )
            records.append(LayerRecord("L12", final))
            self._last_context = context
            return TickResult(
                final_actuation=final,
                trace=TickTrace(context, tuple(records), fault_layer,
                    None if self._stage_order == LAYER_ORDER else self._stage_order),
            )
        finally:
            if timing_started_ns is not None:
                wall_ns = time.perf_counter_ns() - timing_started_ns
                cpu_ns = time.thread_time_ns() - cpu_started_ns
                self._observe_timing("L12", wall_ns)
                self._observe_timing("L12" + "_CPU", cpu_ns)

    def _tick_order_fault(self, context: TickContext) -> str | None:
        previous = self._last_context
        if previous is None:
            return None
        if context.tick_id != previous.tick_id + 1:
            return "INVALID_TICK_ORDER"
        if context.monotonic_ns <= previous.monotonic_ns:
            return "INVALID_TICK_ORDER"
        return None

    def _next_layer_name(self, records: list[LayerRecord]) -> str:
        return self._stage_order[len(records)]

    def _evaluate(
        self,
        records: list[LayerRecord],
        name: str,
        expected_type: type[_T],
        context: TickContext,
        function: Callable[..., _T],
        *args: object,
    ) -> _T:
        timing_started_ns = (
            time.perf_counter_ns() if self._timing_observer is not None else None
        )
        cpu_started_ns = time.thread_time_ns() if timing_started_ns is not None else None
        try:
            value = function(*args)
            if not isinstance(value, expected_type):
                raise TypeError(
                    f"{name} returned {type(value).__name__}, "
                    f"expected {expected_type.__name__}"
                )
            if value.context != context:
                raise ValueError(f"{name} returned a value from a different tick")
            records.append(LayerRecord(name, value))
            return value
        finally:
            if timing_started_ns is not None:
                wall_ns = time.perf_counter_ns() - timing_started_ns
                cpu_ns = time.thread_time_ns() - cpu_started_ns
                self._observe_timing(name, wall_ns)
                self._observe_timing(name + "_CPU", cpu_ns)


__all__ = [
    "LAYER_ORDER",
    "CORE_LAYER_ORDER",
    "LayerFaultEvidence",
    "LayerRecord",
    "LayerValue",
    "PipelineLayers",
    "TickEngine",
    "TickExecutionError",
    "TickInputs",
    "TickResult",
    "TickTrace",
]
