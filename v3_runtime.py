"""Production-shaped resident owner loop for the native V3 composition."""

from __future__ import annotations

import time
import sys
from collections.abc import Callable
from dataclasses import dataclass, replace

from v3.adapters.gpio_motor import PwmGpioBackend
from v3.adapters.live_encoder import NativeEncoderSource
from v3.adapters.live_imu import NativeImuSource
from v3.adapters.live_lidar import NativeLidarSource
from v3.adapters.live_inputs import LiveDeviceSource
from v3.adapters.multirate_inputs import MultiRateLiveInputReader
from v3.composition.native_sensor_inputs import (
    NativeSensorHardwareConfig,
    NativeSensorInputOwner,
)
from v3.composition.resident_live_control import ResidentLiveControlConfig
from v3.composition.resident_physical_control import (
    ResidentPhysicalControlComposition,
    ResidentPhysicalControlConfig,
)
from v3.capture_rate import CONTROL_CAPTURE_HZ, validate_capture_hz
from v3.capture_behavior import DecisionReplaySample
from v3.contracts import LifecycleState, SafetyDecision, TickContext
from v3.device_health_policy import PRODUCTION_CRITICAL_DEVICE_IDS
from v3.engine import TickExecutionError, TickResult
from v3.execution import (
    CaptureRecord,
    ExecutionRecord,
    REPLAY_STATE_CHECKPOINT_INTERVAL_NS,
)
from v3.ports import CommandGateway, DeviceReader
from v3.runtime_performance import (
    RuntimeTimingAccumulator,
    RuntimeTimingEvidence,
    RuntimeAffinityConfig,
    apply_current_affinity,
)
from v3_bounded_runtime import BoundedPhysicalRuntimeConfig, RUN_FAULT, RUN_OK


from v3.composition.runtime_config import ResidentPhysicalRuntimeConfig


@dataclass(frozen=True, slots=True)
class ResidentRuntimeReport:
    """Compact terminal status returned after resident output ownership closes."""

    status: int
    exit_reason: str
    tick_count: int
    normal_tick_count: int
    last_tick_id: int | None
    final_lifecycle: LifecycleState
    final_safety_decision: SafetyDecision | None
    final_reason: str | None
    fault_layer: str | None
    operator_stopped: bool
    timing: RuntimeTimingEvidence | None = None

    def __post_init__(self) -> None:
        if self.status not in (RUN_OK, RUN_FAULT):
            raise ValueError("status must be RUN_OK or RUN_FAULT")
        if not isinstance(self.exit_reason, str) or not self.exit_reason:
            raise ValueError("exit_reason must be non-empty")
        for value, name in (
            (self.tick_count, "tick_count"),
            (self.normal_tick_count, "normal_tick_count"),
        ):
            if not isinstance(value, int) or isinstance(value, bool) or value < 0:
                raise ValueError(f"{name} must be a non-negative integer")
        if self.normal_tick_count > self.tick_count:
            raise ValueError("normal_tick_count cannot exceed tick_count")
        if self.last_tick_id is not None and (
            not isinstance(self.last_tick_id, int)
            or isinstance(self.last_tick_id, bool)
            or self.last_tick_id < 0
        ):
            raise ValueError("last_tick_id must be non-negative or None")
        if not isinstance(self.final_lifecycle, LifecycleState):
            raise TypeError("final_lifecycle must be LifecycleState")
        if self.final_safety_decision is not None and not isinstance(
            self.final_safety_decision,
            SafetyDecision,
        ):
            raise TypeError("final_safety_decision must be SafetyDecision or None")
        if type(self.operator_stopped) is not bool:
            raise TypeError("operator_stopped must be bool")
        if self.timing is not None and not isinstance(
            self.timing, RuntimeTimingEvidence
        ):
            raise TypeError("timing must be RuntimeTimingEvidence or None")

    def as_dict(self) -> dict[str, object]:
        """Return terminal status plus passive scheduling evidence."""

        payload: dict[str, object] = {
            "schema": "R2B4_V3_RESIDENT_RUNTIME_REPORT_V2",
            "status": "PASS" if self.status == RUN_OK else "FAULT",
            "run_status": self.status,
            "exit_reason": self.exit_reason,
            "tick_count": self.tick_count,
            "normal_tick_count": self.normal_tick_count,
            "last_tick_id": self.last_tick_id,
            "final_lifecycle": self.final_lifecycle.value,
            "final_safety_decision": (
                self.final_safety_decision.value
                if self.final_safety_decision is not None
                else None
            ),
            "final_reason": self.final_reason,
            "fault_layer": self.fault_layer,
            "operator_stopped": self.operator_stopped,
            "termination_class": self.termination_class,
        }
        if self.timing is not None:
            payload["timing"] = self.timing.as_dict()
        return payload

    @property
    def termination_class(self) -> str:
        """Expose verified-close safety without replacing the FAULT lifecycle."""

        if self.last_tick_id is None:
            return "OUTPUT_NOT_OPENED"
        if self.status == RUN_FAULT:
            return "FAULT_SAFE_LOW"
        return "SHUTDOWN_SAFE_LOW"


def _read_monotonic_ns(
    monotonic_ns: Callable[[], int],
    previous_ns: int | None,
) -> int:
    value = monotonic_ns()
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError("monotonic_ns must return a non-negative integer")
    if previous_ns is not None and value < previous_ns:
        raise RuntimeError("monotonic clock moved backwards")
    return value


def _stop_is_requested(stop_requested: Callable[[], bool]) -> bool:
    value = stop_requested()
    if type(value) is not bool:
        raise TypeError("stop_requested must return bool")
    return value


def _report(
    *,
    runtime: ResidentPhysicalControlComposition | None,
    last_result: TickResult | None,
    status: int,
    exit_reason: str,
    normal_tick_count: int,
    operator_stopped: bool,
    timing: RuntimeTimingEvidence | None = None,
) -> ResidentRuntimeReport:
    return ResidentRuntimeReport(
        status=status,
        exit_reason=exit_reason,
        tick_count=normal_tick_count + int(operator_stopped and last_result is not None),
        normal_tick_count=normal_tick_count,
        last_tick_id=(
            int(last_result.trace.context.tick_id)
            if last_result is not None
            else None
        ),
        final_lifecycle=(
            runtime.lifecycle if runtime is not None else LifecycleState.SHUTDOWN
        ),
        final_safety_decision=(
            last_result.final_actuation.safety_decision
            if last_result is not None
            else None
        ),
        final_reason=(
            last_result.final_actuation.reason
            if last_result is not None
            else None
        ),
        fault_layer=(
            last_result.trace.fault_layer if last_result is not None else None
        ),
        operator_stopped=operator_stopped,
        timing=timing,
    )


def run_resident_physical_control(
    encoder_source: NativeEncoderSource,
    imu_source: NativeImuSource,
    lidar_source: NativeLidarSource,
    command_gateway: CommandGateway,
    gpio_backend: PwmGpioBackend,
    config: ResidentPhysicalRuntimeConfig,
    *,
    auxiliary_sources: tuple[LiveDeviceSource, ...] = (),
    device_reader: DeviceReader | None = None,
    stop_requested: Callable[[], bool],
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
    sleep: Callable[[float], None] = time.sleep,
    tick_observer: Callable[[TickResult], None] | None = None,
    readiness_observer: Callable[[TickResult, bool], None] | None = None,
    record_observer: Callable[[CaptureRecord], None] | None = None,
    record_observer_hz: int = CONTROL_CAPTURE_HZ,
    decision_observer: Callable[[CaptureRecord], None] | None = None,
    timing_enabled: bool = False,
    trajectory_rollout_backend: object | None = None,
    navigation_backend: object | None = None,
) -> ResidentRuntimeReport:
    """Run until signal/stop or fault, then release every physical capability."""

    if not isinstance(config, ResidentPhysicalRuntimeConfig):
        raise TypeError("config must be ResidentPhysicalRuntimeConfig")
    for callback, name in (
        (stop_requested, "stop_requested"),
        (monotonic_ns, "monotonic_ns"),
        (sleep, "sleep"),
    ):
        if not callable(callback):
            raise TypeError(f"{name} must be callable")
    if not callable(getattr(command_gateway, "snapshot", None)):
        raise TypeError("command_gateway must provide a callable snapshot method")
    if device_reader is not None and not callable(
        getattr(device_reader, "read", None)
    ):
        raise TypeError("device_reader must provide a callable read method")
    if tick_observer is not None and not callable(tick_observer):
        raise TypeError("tick_observer must be callable or None")
    if readiness_observer is not None and not callable(readiness_observer):
        raise TypeError("readiness_observer must be callable or None")
    if record_observer is not None and not callable(record_observer):
        raise TypeError("record_observer must be callable or None")
    if decision_observer is not None and not callable(decision_observer):
        raise TypeError("decision_observer must be callable or None")
    def observe_capture(callback, record):
        nonlocal record_observer, decision_observer
        if callback is None:
            return
        try:
            if callback(record) is False:
                record_observer = decision_observer = None
        except Exception as exc:
            record_observer = decision_observer = None
            print(f"capture disabled: {type(exc).__name__}:{exc}", file=sys.stderr, flush=True)

    resolved_record_hz = validate_capture_hz(record_observer_hz)
    record_period_ns = 1_000_000_000 // resolved_record_hz
    if type(timing_enabled) is not bool:
        raise TypeError("timing_enabled must be bool")
    timing = (
        RuntimeTimingAccumulator(config.tick_period_ns)
        if timing_enabled
        else None
    )
    if _stop_is_requested(stop_requested):
        return _report(
            runtime=None,
            last_result=None,
            status=RUN_OK,
            exit_reason="STOP_REQUESTED_BEFORE_START",
            normal_tick_count=0,
            operator_stopped=True,
        )

    first_deadline_ns = _read_monotonic_ns(monotonic_ns, None)
    runtime = ResidentPhysicalControlComposition(
        encoder_source,
        imu_source,
        lidar_source,
        command_gateway,
        gpio_backend,
        config.composition,
        auxiliary_sources=auxiliary_sources,
        device_reader=device_reader,
        trajectory_rollout_backend=trajectory_rollout_backend,
        navigation_backend=navigation_backend,
    )
    if timing is not None:
        runtime.set_timing_observer(timing.observe_control_phase)
    previous_clock_ns = first_deadline_ns
    previous_tick_ns: int | None = None
    next_deadline_ns = first_deadline_ns
    tick_id = 0
    normal_tick_count = 0
    last_checkpoint_ns: int | None = None
    next_record_observer_ns: int | None = None
    last_result: TickResult | None = None
    try:
        while True:
            shutdown_requested = _stop_is_requested(stop_requested)
            now_ns = _read_monotonic_ns(monotonic_ns, previous_clock_ns)
            previous_clock_ns = now_ns
            while not shutdown_requested and now_ns < next_deadline_ns:
                sleep((next_deadline_ns - now_ns) / 1_000_000_000.0)
                shutdown_requested = _stop_is_requested(stop_requested)
                if shutdown_requested:
                    break
                now_ns = _read_monotonic_ns(monotonic_ns, previous_clock_ns)
                previous_clock_ns = now_ns

            if previous_tick_ns is not None and now_ns <= previous_tick_ns:
                raise RuntimeError("monotonic clock did not advance between ticks")
            begin_tick = getattr(device_reader, "begin_tick", None)
            if begin_tick is not None and not shutdown_requested:
                context = begin_tick(tick_id)
                now_ns = context.monotonic_ns
                previous_clock_ns = now_ns
            else:
                context = TickContext(tick_id, now_ns)
            scheduled_capture_record = bool(
                record_observer is not None
                and (resolved_record_hz == CONTROL_CAPTURE_HZ
                    or next_record_observer_ns is None
                    or context.monotonic_ns >= next_record_observer_ns)
            )
            replay_checkpoint_before = None
            if (record_observer is not None
                    and config.composition.live_control.control.navigation.full_nav2_enabled
                    and (scheduled_capture_record or shutdown_requested)):
                # Only the compact Motion Core state is sampled. This happens
                # before its decision and never advances a measurement time.
                # A recorder failure relinquishes observation, not operation.
                checkpoint_started_ns = time.perf_counter_ns()
                try:
                    replay_checkpoint_before = runtime.checkpoint()
                except Exception as exc:
                    record_observer = decision_observer = None
                    print(f"capture sample checkpoint disabled: {type(exc).__name__}:{exc}",
                        file=sys.stderr, flush=True)
                if timing is not None:
                    timing.observe_control_phase("CAPTURE_CHECKPOINT",
                        time.perf_counter_ns() - checkpoint_started_ns)
            if shutdown_requested:
                # Keep phase counts aligned with normal_tick_count; shutdown has
                # separate safety semantics and is excluded from coarse control timing.
                if timing is not None:
                    runtime.set_timing_observer(None)
                try:
                    last_result, record = runtime.shutdown_execution(context)
                except TickExecutionError as exc:
                    if record_observer is not None and exc.capture_record is not None:
                        observe_capture(record_observer, exc.capture_record)
                    if decision_observer is not None and exc.capture_record is not None:
                        observe_capture(decision_observer, exc.capture_record)
                    raise
                if isinstance(record, ExecutionRecord) and replay_checkpoint_before is not None:
                    record = replace(record, replay_sample=DecisionReplaySample(
                        record.inputs, replay_checkpoint_before, record.result))
                if record_observer is not None:
                    if timing is not None and isinstance(record, ExecutionRecord):
                        timing_window = timing.take_capture_window()
                        if timing_window is not None:
                            record = replace(record, evidence=record.evidence+(timing_window,))
                    observe_capture(record_observer, record)
                if decision_observer is not None:
                    observe_capture(decision_observer, record)
                if tick_observer is not None:
                    tick_observer(last_result)
                if readiness_observer is not None:
                    readiness_observer(last_result, False)
                shutdown_fault = bool(
                    last_result.trace.fault_layer is not None
                    or last_result.final_actuation.safety_decision
                    is SafetyDecision.FAULT
                )
                return _report(
                    runtime=runtime,
                    last_result=last_result,
                    status=RUN_FAULT if shutdown_fault else RUN_OK,
                    exit_reason=(
                        "SHUTDOWN_FAULT" if shutdown_fault else "STOP_REQUESTED"
                    ),
                    normal_tick_count=normal_tick_count,
                    operator_stopped=True,
                    timing=(timing.snapshot() if timing is not None else None),
                )

            if timing is not None:
                timing.observe_tick_start(now_ns, next_deadline_ns)
            work_started_ns = time.perf_counter_ns()
            control_started_ns = work_started_ns
            try:
                last_result, record = runtime.tick_execution(context)
            except TickExecutionError as exc:
                if record_observer is not None and exc.capture_record is not None:
                    observe_capture(record_observer, exc.capture_record)
                if decision_observer is not None and exc.capture_record is not None:
                    observe_capture(decision_observer, exc.capture_record)
                raise
            control_completed_ns = time.perf_counter_ns()
            if isinstance(record, ExecutionRecord) and replay_checkpoint_before is not None:
                record = replace(record, replay_sample=DecisionReplaySample(
                    record.inputs, replay_checkpoint_before, record.result))
            if timing is not None:
                timing.observe_control(control_completed_ns - control_started_ns)

            # L6 may have created a new immutable rollout request during this
            # completed tick. Dispatch it now, before observation callbacks and
            # before the scheduler sleep. The worker still has no navigation
            # authority and its result remains invisible until a later input
            # closure freezes it into PlannerInput.
            if (
                last_result.trace.fault_layer is None
                and last_result.final_actuation.safety_decision is not SafetyDecision.FAULT
            ):
                dispatch_ns = _read_monotonic_ns(monotonic_ns, previous_clock_ns)
                previous_clock_ns = dispatch_ns
                dispatch_started_ns = time.perf_counter_ns()
                dispatched = runtime.dispatch_pending_planner_request(dispatch_ns)
                dispatch_completed_ns = time.perf_counter_ns()
                if timing is not None and dispatched:
                    timing.observe_control_phase(
                        "ASYNC_L6_DISPATCH",
                        dispatch_completed_ns - dispatch_started_ns,
                    )

            observer_started_ns = time.perf_counter_ns()
            if decision_observer is not None:
                observe_capture(decision_observer, record)
            force_capture_record = bool(
                last_result.trace.fault_layer is not None
                or last_result.final_actuation.safety_decision is SafetyDecision.FAULT
            )
            if record_observer is not None and (scheduled_capture_record or force_capture_record):
                if timing is not None and isinstance(record, ExecutionRecord):
                    timing_window = timing.take_capture_window()
                    if timing_window is not None:
                        record = replace(record, evidence=record.evidence+(timing_window,))
                checkpoint_started_ns = time.perf_counter_ns()
                checkpoint_created = False
                if (
                    resolved_record_hz == CONTROL_CAPTURE_HZ
                    and not config.composition.live_control.control.navigation.full_nav2_enabled
                    and isinstance(record, ExecutionRecord)
                    and record.result.trace.fault_layer is None
                    and (
                        last_checkpoint_ns is None
                        or context.monotonic_ns - last_checkpoint_ns
                        >= REPLAY_STATE_CHECKPOINT_INTERVAL_NS
                    )
                ):
                    try:
                        record = replace(record, state_checkpoint_after=runtime.checkpoint())
                        last_checkpoint_ns = context.monotonic_ns
                        checkpoint_created = True
                    except Exception as exc:
                        record_observer = decision_observer = None
                        print(f"capture checkpoint disabled: {type(exc).__name__}:{exc}", file=sys.stderr, flush=True)
                if timing is not None and checkpoint_created:
                    timing.observe_control_phase(
                        "CAPTURE_CHECKPOINT",
                        time.perf_counter_ns() - checkpoint_started_ns,
                    )
                capture_started_ns = time.perf_counter_ns()
                observe_capture(record_observer, record)
                if timing is not None:
                    timing.observe_control_phase(
                        "CAPTURE_TAP",
                        time.perf_counter_ns() - capture_started_ns,
                    )
                if scheduled_capture_record and resolved_record_hz != CONTROL_CAPTURE_HZ:
                    if next_record_observer_ns is None:
                        next_record_observer_ns = context.monotonic_ns + record_period_ns
                    else:
                        missed = max(0, context.monotonic_ns - next_record_observer_ns) // record_period_ns
                        next_record_observer_ns += (missed + 1) * record_period_ns
            if tick_observer is not None:
                tick_observer(last_result)
            if readiness_observer is not None:
                readiness_observer(last_result, runtime.ready_for_active)
            observers_completed_ns = time.perf_counter_ns()
            if timing is not None:
                timing.observe_observer(observers_completed_ns - observer_started_ns)
                timing.observe_work(observers_completed_ns - work_started_ns)
            normal_tick_count += 1
            previous_tick_ns = now_ns
            if runtime.lifecycle is LifecycleState.FAULT:
                return _report(
                    runtime=runtime,
                    last_result=last_result,
                    status=RUN_FAULT,
                    exit_reason="RUNTIME_FAULT",
                    normal_tick_count=normal_tick_count,
                    operator_stopped=False,
                    timing=(timing.snapshot() if timing is not None else None),
                )
            tick_id += 1
            completed_ns = _read_monotonic_ns(monotonic_ns, previous_clock_ns)
            previous_clock_ns = completed_ns
            next_deadline_ns += config.tick_period_ns
            if next_deadline_ns <= completed_ns:
                missed = (completed_ns - next_deadline_ns) // config.tick_period_ns + 1
                next_deadline_ns += missed * config.tick_period_ns
    finally:
        runtime.close()


def run_owned_resident_physical_control(
    sensor_inputs: NativeSensorInputOwner,
    command_gateway: CommandGateway,
    gpio_backend: PwmGpioBackend,
    config: ResidentPhysicalRuntimeConfig,
    *,
    stop_requested: Callable[[], bool],
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
    sleep: Callable[[float], None] = time.sleep,
    tick_observer: Callable[[TickResult], None] | None = None,
    readiness_observer: Callable[[TickResult, bool], None] | None = None,
    record_observer: Callable[[CaptureRecord], None] | None = None,
    record_observer_hz: int = CONTROL_CAPTURE_HZ,
    decision_observer: Callable[[CaptureRecord], None] | None = None,
    timing_enabled: bool = False,
    trajectory_rollout_backend: object | None = None,
    navigation_backend: object | None = None,
    enable_multirate_inputs: bool = True,
    input_affinity: RuntimeAffinityConfig | None = None,
    multirate_config=None,
    localization_source=None,
) -> ResidentRuntimeReport:
    """Run the resident path and always close the sole concrete input owner."""

    from r2b4_hardware.peripheral_client import NativePeripheralClient
    if not isinstance(sensor_inputs, (NativeSensorInputOwner, NativePeripheralClient)):
        raise TypeError("sensor_inputs must be a native input owner or independent peripheral client")
    if type(enable_multirate_inputs) is not bool:
        raise TypeError("enable_multirate_inputs must be bool")
    if input_affinity is not None and not isinstance(input_affinity, RuntimeAffinityConfig):
        raise TypeError("input_affinity must be RuntimeAffinityConfig or None")

    input_reader: MultiRateLiveInputReader | None = None
    try:
        if enable_multirate_inputs:
            worker_initializer: Callable[[str], None] | None = None
            if input_affinity is not None and input_affinity.enabled:
                worker_masks = {
                    "l0-critical-WHEEL_ENCODERS": input_affinity.l0_encoder_cpus,
                    "l0-critical-BNO055_IMU": input_affinity.l0_imu_cpus,
                    "l0-critical-RPLIDAR_C1": input_affinity.l0_lidar_cpus,
                    "l0-aux": input_affinity.l0_aux_cpus,
                }

                def _pin_input_worker(role: str) -> None:
                    apply_current_affinity(worker_masks[role], role={
                        "l0-critical-WHEEL_ENCODERS": "l0-encoder",
                        "l0-critical-BNO055_IMU": "l0-imu",
                        "l0-critical-RPLIDAR_C1": "l0-lidar",
                        "l0-aux": "l0-aux",
                    }[role],
                                           strict=input_affinity.strict)

                worker_initializer = _pin_input_worker
            acquisition_sources = (*sensor_inputs.sources, *sensor_inputs.auxiliary_sources)
            if localization_source is not None:
                acquisition_sources = (*localization_source.wrap_sources(acquisition_sources), localization_source)
            input_reader = MultiRateLiveInputReader(
                acquisition_sources,
                critical_device_ids=PRODUCTION_CRITICAL_DEVICE_IDS,
                config=multirate_config,
                monotonic_ns=monotonic_ns,
                worker_initializer=worker_initializer,
            )
        if localization_source is not None and not enable_multirate_inputs:
            raise ValueError("external localization requires the multirate acquisition edge")
        return run_resident_physical_control(
            *sensor_inputs.sources,
            command_gateway,
            gpio_backend,
            config,
            auxiliary_sources=sensor_inputs.auxiliary_sources,
            device_reader=input_reader,
            stop_requested=stop_requested,
            monotonic_ns=monotonic_ns,
            sleep=sleep,
            tick_observer=tick_observer,
            readiness_observer=readiness_observer,
            record_observer=record_observer,
            record_observer_hz=record_observer_hz,
            decision_observer=decision_observer,
            timing_enabled=timing_enabled,
            trajectory_rollout_backend=trajectory_rollout_backend,
            navigation_backend=navigation_backend,
        )
    finally:
        try:
            if input_reader is not None:
                input_reader.close()
        finally:
            sensor_inputs.close()


__all__ = [
    "ResidentPhysicalRuntimeConfig",
    "ResidentRuntimeReport",
    "run_owned_resident_physical_control",
    "run_resident_physical_control",
]
