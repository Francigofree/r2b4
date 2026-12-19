"""Production process boundary for the native resident V3 hardware runtime."""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Any

from v3.adapters.bounded_command import BoundedTeleopProfile
from v3.adapters.resident_command import (
    AtomicResidentCommandGateway,
    AsyncResidentCommandGateway,
    ResidentCommandMailboxConfig,
)
from v3.capture import CaptureSink, CaptureWindowConfig, TriggeredCaptureWorker
from v3.capture_rate import CAPTURE_HZ_VALUES, CONTROL_CAPTURE_HZ, DEFAULT_CAPTURE_HZ, validate_capture_hz
from v3.capture_behavior import project_behavior_record
from v3.local_costmap_capture import LOCAL_COSTMAP_TOPIC, pack_local_costmap
from v3.mcap_capture import McapCaptureConfig, McapCaptureConsumer
from v3.observation import ObservationHub
from v3.hri_evidence import HriEventFollower, hri_clock_epoch
from v3.public_runtime_evidence import PublicRuntimeEventFollower
from v3.adapters.native_lidar_port import (
    TimedPoseReference,
    NativeLidarPortConfig,
    open_native_lidar_port,
)
from v3.adapters.process_lidar_port import open_process_lidar_port
from v3.adapters.process_imu_device import ProcessBno055Device
from v3.process_sidecars import (
    ProcessMcapCaptureSession,
    ProcessResidentStatusPublisher,
)
from v3.resident_status import (
    RESIDENT_PROCESS_STATUS_SCHEMA,
    _atomic_private_json,
    _tick_status,
)
from v3.composition.native_sensor_inputs import NativeSensorHardwareConfig
from v3.engine import TickResult
from v3.execution import CaptureRecord
from v3.runtime_performance import (
    RuntimeAffinityConfig,
    apply_process_affinity_layout,
    temporary_current_affinity,
)
from v3_bounded_config import (
    NativeSensorPolicyConfig,
    load_bounded_physical_runtime_config,
)
from v3_hardware_runtime import (
    RESIDENT_PHYSICAL_RUN_APPROVAL,
    ResidentRuntimeReport,
    run_native_hardware_resident_control,
)
from v3_runtime import ResidentPhysicalRuntimeConfig


PROJECT_ROOT = Path(__file__).resolve().parent


@dataclass(frozen=True, slots=True)
class ResidentStatusConfig:
    """One private atomic status target outside the motor-control thread."""

    path: Path
    file_mode: int = 0o600
    effective_config: object | None = None

    def __post_init__(self) -> None:
        path = Path(self.path)
        if not path.is_absolute():
            raise ValueError("status path must be absolute")
        object.__setattr__(self, "path", path)
        if (
            not isinstance(self.file_mode, int)
            or isinstance(self.file_mode, bool)
            or self.file_mode != 0o600
        ):
            raise ValueError("status file_mode must be 0o600")


class SignalStop:
    """Minimal SIGINT/SIGTERM latch consumed by the resident owner loop."""

    __slots__ = ("requested", "signum")

    def __init__(self) -> None:
        self.requested = False
        self.signum: int | None = None

    def handle(self, signum: int, _frame: Any) -> None:
        self.signum = int(signum)
        self.requested = True

    def __call__(self) -> bool:
        return self.requested


class SignalCaptureTrigger:
    """Passive SIGUSR1 latch; it grants no command or runtime authority."""

    __slots__ = ("requested",)

    def __init__(self) -> None:
        self.requested = False

    def handle(self, _signum: int, _frame: Any) -> None:
        self.requested = True

    def consume(self) -> bool:
        value = self.requested
        self.requested = False
        return value


class _PassiveCaptureSession:
    """Compatibility wrapper for explicit whole-session capture in older callers."""

    __slots__ = ("_triggered", "_worker")

    def __init__(self, sink: CaptureSink, output_path: Path) -> None:
        if not isinstance(sink, CaptureSink):
            raise TypeError("sink must be CaptureSink")
        self._worker = TriggeredCaptureWorker(
            sink,
            output_path,
            CaptureWindowConfig(
                pre_event_ns=0,
                post_event_ns=2**63 - 1,
            ),
        )
        self._triggered = False
        self._worker.start()

    @property
    def failed(self) -> bool:
        return self._worker.failed

    def start(self) -> None:
        self._worker.start()

    def observe(self, record: CaptureRecord) -> None:
        if not self._triggered:
            context = record.inputs.context if hasattr(record, "inputs") and record.inputs is not None else record.context
            self._worker.trigger("EXPLICIT_WHOLE_SESSION", context.monotonic_ns)
            self._triggered = True
        self._worker.observe(record)

    def observe_raw_lidar(self, snapshot: object | None) -> None:
        self._worker.observe_raw_lidar(snapshot)

    def trigger(self, reason: str = "MANUAL", monotonic_ns: int | None = None) -> None:
        self._worker.trigger(reason, monotonic_ns)

    def finalize(
        self,
        report: ResidentRuntimeReport | None,
        *,
        error: BaseException | None = None,
    ) -> Path | None:
        status = "PASS" if error is None and report is not None and report.status == 0 else "FAULT"
        return self._worker.finish(status, terminal=True)


class TriggeredCaptureSession:
    """Default process capture: bounded pre/post ring with fault/manual trigger."""

    __slots__ = ("_worker",)

    def __init__(
        self,
        sink: CaptureSink,
        output_path: Path,
        config: CaptureWindowConfig | None = None,
    ) -> None:
        self._worker = TriggeredCaptureWorker(sink, output_path, config)

    @property
    def failed(self) -> bool:
        return self._worker.failed

    def start(self) -> None:
        self._worker.start()

    def observe(self, record: CaptureRecord) -> None:
        self._worker.observe(record)

    def observe_raw_lidar(self, snapshot: object | None) -> None:
        self._worker.observe_raw_lidar(snapshot)

    def trigger(self, reason: str = "MANUAL", monotonic_ns: int | None = None) -> None:
        self._worker.trigger(reason, monotonic_ns)

    def finalize(
        self,
        report: ResidentRuntimeReport | None,
        *,
        error: BaseException | None = None,
    ) -> Path | None:
        status = "PASS" if error is None and report is not None and report.status == 0 else "FAULT"
        return self._worker.finish(status, terminal=True)


class McapCaptureSession:
    """Process-owned Hub lifecycle and passive MCAP consumer."""

    def __init__(self, capture_id: str, output_path: Path, *,
                 configuration: Mapping[str, object], metadata: Mapping[str, object] | None = None,
                 config: McapCaptureConfig | None = None, capacity: int = 256,
                 project_root: str | Path | None = None) -> None:
        self.hub = ObservationHub()
        self.config = config or McapCaptureConfig()
        self._last_localmap_bucket = None
        from v3.capture_navigation import NavigationDecisionRecorder
        self._navigation_recorder = NavigationDecisionRecorder()
        self.subscription = self.hub.subscribe_reliable(
            "capture", capacity=capacity, required=True,
        )
        self.worker = McapCaptureConsumer(capture_id, output_path,
                                         subscription=self.subscription,
                                         configuration=configuration, metadata=metadata, config=self.config)
        self._public_events = PublicRuntimeEventFollower(project_root) if project_root is not None else None
        self._hri_events = HriEventFollower(project_root) if project_root is not None else None
        self._public_stop = threading.Event()
        self._public_thread = None

    @property
    def failed(self) -> bool:
        return self.worker.failed

    def start(self) -> None:
        self.worker.start()
        if self._public_events is not None:
            self._public_events.start()
            self._hri_events.start()
            self._public_thread = threading.Thread(target=self._follow_public_events,
                name="v3-runtime-evidence", daemon=False)
            self._public_thread.start()

    def _follow_public_events(self) -> None:
        try:
            while not self._public_stop.wait(0.01):
                for follower in (self._public_events, self._hri_events):
                    for topic, payload in follower.drain():
                        self.hub.publish(payload, topic=topic)
            for follower in (self._public_events, self._hri_events):
                for batch in follower.finish():
                    for topic, payload in batch:
                        self.hub.publish(payload, topic=topic)
        finally:
            self._public_events.close()
            self._hri_events.close()

    def observe(self, record: CaptureRecord) -> None:
        if self.hub.has_subscribers("v3.capture_record"):
            behavior = record if self.config.sensor_debug else project_behavior_record(record)
            self.hub.publish(
                behavior,
                topic="v3.capture_record",
            )
            if self.config.navigation_map_hz:
                bucket = behavior.context.monotonic_ns // (1_000_000_000 // self.config.navigation_map_hz)
                if self._last_localmap_bucket is None or bucket > self._last_localmap_bucket:
                    self._last_localmap_bucket = bucket
                    self.hub.publish(pack_local_costmap(record), topic=LOCAL_COSTMAP_TOPIC)

    def trigger(self, reason: str = "MANUAL", monotonic_ns: int | None = None) -> None:
        self.worker.trigger(reason, monotonic_ns)

    def observe_decision(self, record: CaptureRecord) -> None:
        from v3.capture_navigation import NAVIGATION_EVENT_TOPIC
        if self.hub.has_subscribers(NAVIGATION_EVENT_TOPIC):
            event = self._navigation_recorder.observe(record)
            if event is not None:
                self.hub.publish(event, topic=NAVIGATION_EVENT_TOPIC)

    def finalize(self, report: ResidentRuntimeReport | None, *, error: BaseException | None = None) -> Path | None:
        # Called after hardware ownership and every producer have returned.
        timing = getattr(report, "timing", None)
        if timing is not None:
            self.hub.publish({"event_type": "runtime_timing", "timing": timing.as_dict()}, topic="v3.runtime_timing")
        self._public_stop.set()
        if self._public_thread is not None:
            self._public_thread.join(timeout=5.0)
            if self._public_thread.is_alive():
                raise RuntimeError("runtime evidence collector did not stop")
        self.hub.close()
        status = "PASS" if error is None and report is not None and report.status == 0 else "FAULT"
        result = self.worker.finish(status, terminal=True)
        if result is None:
            return None
        return result.path


class AsyncResidentStatusPublisher:
    """Latest-only background writer; tick publication never performs file I/O."""

    __slots__ = (
        "_condition",
        "_config",
        "_error",
        "_finished",
        "_pending",
        "_thread",
    )

    def __init__(self, config: ResidentStatusConfig) -> None:
        if not isinstance(config, ResidentStatusConfig):
            raise TypeError("config must be ResidentStatusConfig")
        self._config = config
        self._condition = threading.Condition()
        self._pending: dict[str, object] | None = None
        self._error: BaseException | None = None
        self._finished = False
        self._thread: threading.Thread | None = None

    @property
    def failed(self) -> bool:
        with self._condition:
            return self._error is not None

    @property
    def error(self) -> BaseException | None:
        with self._condition:
            return self._error

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("status publisher is already started")
        initial = {
            "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
            "state": "BOOTING",
            "monotonic_ns": time.monotonic_ns(),
        }
        _atomic_private_json(self._config.path, initial, self._config.file_mode)
        self._thread = threading.Thread(
            target=self._run,
            name="v3-resident-status",
            daemon=False,
        )
        self._thread.start()

    def publish_tick(
        self,
        result: TickResult,
        ready_for_active: bool = False,
    ) -> None:
        if not isinstance(result, TickResult):
            raise TypeError("result must be TickResult")
        payload = _tick_status(result, ready_for_active)
        with self._condition:
            if self._finished:
                if self._error is not None:
                    return
                raise RuntimeError("status publisher is finished")
            self._pending = payload
            self._condition.notify()

    def finish(
        self,
        *,
        report: ResidentRuntimeReport | None = None,
        error: BaseException | None = None,
    ) -> None:
        if self._thread is None:
            return
        if report is not None and error is not None:
            raise ValueError("finish accepts report or error, not both")
        payload: dict[str, object] = {
            "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
            "state": "STOPPED" if error is None else "ERROR",
            "monotonic_ns": time.monotonic_ns(),
            "report": report.as_dict() if report is not None else None,
            "error_type": type(error).__name__ if error is not None else None,
            "error": str(error) if error is not None else None,
        }
        with self._condition:
            self._pending = payload
            self._finished = True
            self._condition.notify()
        self._thread.join(timeout=5.0)
        if self._thread.is_alive():
            raise RuntimeError("status publisher did not stop")

    def _run(self) -> None:
        while True:
            with self._condition:
                while self._pending is None and not self._finished:
                    self._condition.wait()
                payload = self._pending
                self._pending = None
                should_finish = self._finished
            if payload is not None:
                try:
                    _atomic_private_json(
                        self._config.path,
                        payload,
                        self._config.file_mode,
                    )
                except BaseException as exc:
                    with self._condition:
                        self._error = exc
                        self._finished = True
                    return
            if should_finish:
                return


def run_v3_resident_process(
    counter_gpio_backend: object,
    open_imu_bus: Callable[[int], object],
    open_lidar_port: Callable[
        [Callable[[int], TimedPoseReference | None]],
        object,
    ],
    motor_gpio_backend: object,
    command_gateway: AtomicResidentCommandGateway,
    runtime_config: ResidentPhysicalRuntimeConfig,
    status_publisher: AsyncResidentStatusPublisher | ProcessResidentStatusPublisher,
    *,
    approval: str,
    stop_requested: Callable[[], bool],
    capture_session: _PassiveCaptureSession | TriggeredCaptureSession | McapCaptureSession | ProcessMcapCaptureSession | None = None,
    capture_trigger_requested: Callable[[], bool] | None = None,
    affinity_config: RuntimeAffinityConfig | None = None,
    open_imu_device: Callable | None = None,
    run_hardware: Callable[..., ResidentRuntimeReport] = run_native_hardware_resident_control,
    capture_hz: int = CONTROL_CAPTURE_HZ,
    runtime_edges=None,
    peripheral_config_id=None,
    resources_released=None,
) -> ResidentRuntimeReport:
    """Run canonical control; passive observation failures cannot stop it."""

    if not isinstance(command_gateway, AtomicResidentCommandGateway):
        raise TypeError("command_gateway must be AtomicResidentCommandGateway")
    if not isinstance(runtime_config, ResidentPhysicalRuntimeConfig):
        raise TypeError("runtime_config must be ResidentPhysicalRuntimeConfig")
    if not isinstance(
        status_publisher,
        (AsyncResidentStatusPublisher, ProcessResidentStatusPublisher),
    ):
        raise TypeError("status_publisher must be a resident status publisher")
    if not callable(stop_requested):
        raise TypeError("stop_requested must be callable")
    if not callable(run_hardware):
        raise TypeError("run_hardware must be callable")
    resolved_capture_hz = validate_capture_hz(capture_hz)
    if capture_session is not None and not isinstance(
        capture_session,
        (
            _PassiveCaptureSession,
            TriggeredCaptureSession,
            McapCaptureSession,
            ProcessMcapCaptureSession,
        ),
    ):
        raise TypeError("capture_session must be a process capture session or None")
    if capture_trigger_requested is not None and not callable(capture_trigger_requested):
        raise TypeError("capture_trigger_requested must be callable or None")
    if affinity_config is not None and not isinstance(
        affinity_config, RuntimeAffinityConfig
    ):
        raise TypeError("affinity_config must be RuntimeAffinityConfig or None")

    affinity = affinity_config or RuntimeAffinityConfig(enabled=False)
    if affinity.enabled:
        apply_process_affinity_layout(affinity)
    report: ResidentRuntimeReport | None = None
    caught: BaseException | None = None
    capture_error: Exception | None = None
    hardware_released = False

    def hardware_release():
        nonlocal hardware_released
        hardware_released = True

    def observe_capture(method, *args, **kwargs):
        nonlocal capture_error
        if capture_error is not None:
            return False
        try:
            result = method(*args, **kwargs)
            if capture_session is not None and capture_session.failed:
                raise RuntimeError("capture transport unavailable or lossy")
            return result
        except Exception as exc:
            capture_error = exc
            return False

    if capture_session is not None:
        with temporary_current_affinity(
            affinity.capture_cpus if affinity.enabled else None,
            role="capture",
            strict=affinity.strict,
        ):
            observe_capture(capture_session.start)

    def combined_stop() -> bool:
        if (
            capture_session is not None
            and capture_trigger_requested is not None
            and capture_trigger_requested()
        ):
            observe_capture(capture_session.trigger, "SIGUSR1")
        value = stop_requested()
        if type(value) is not bool:
            raise TypeError("stop_requested must return bool")
        return value

    status_error = None

    def observe_status(method, *args, **kwargs):
        nonlocal status_error
        if status_error is not None:
            return
        try:
            method(*args, **kwargs)
        except Exception as exc:
            status_error = exc

    try:
        if isinstance(command_gateway, AsyncResidentCommandGateway):
            command_gateway.start()
        with temporary_current_affinity(
            affinity.status_cpus if affinity.enabled else None,
            role="status",
            strict=affinity.strict,
        ):
            observe_status(status_publisher.start)
        hardware_kwargs: dict[str, object] = {
            "approval": approval,
            "stop_requested": combined_stop,
            "readiness_observer": lambda *args: observe_status(status_publisher.publish_tick, *args),
        }
        if resources_released is not None:
            hardware_kwargs["resource_release_observer"] = hardware_release
        if runtime_edges is not None:
            hardware_kwargs["runtime_edges"] = runtime_edges
        if peripheral_config_id is not None:
            hardware_kwargs["peripheral_config_id"] = peripheral_config_id
        if affinity_config is not None:
            hardware_kwargs["affinity_config"] = affinity_config
        if open_imu_device is not None:
            hardware_kwargs["open_imu_device"] = open_imu_device
        if capture_session is not None:
            hardware_kwargs["record_observer_hz"] = resolved_capture_hz
        if isinstance(capture_session, (McapCaptureSession, ProcessMcapCaptureSession)):
            hardware_kwargs["decision_observer"] = lambda record: observe_capture(capture_session.observe_decision, record)
        if isinstance(capture_session, McapCaptureSession):
            hardware_kwargs["record_observer"] = lambda record: observe_capture(capture_session.observe, record)
        elif capture_session is not None:
            hardware_kwargs["record_observer"] = lambda record: observe_capture(capture_session.observe, record)
        report = run_hardware(
            counter_gpio_backend,
            open_imu_bus,
            open_lidar_port,
            command_gateway,
            motor_gpio_backend,
            runtime_config,
            **hardware_kwargs,
        )
    except BaseException as exc:
        caught = exc
    finally:
        if isinstance(command_gateway, AsyncResidentCommandGateway):
            try:
                command_gateway.close()
            except BaseException as exc:
                caught = caught or exc
        # Always close the passive workers, even when publication was already
        # disabled. A cached observer failure must not skip lifecycle cleanup.
        try:
            if resources_released is not None and isinstance(status_publisher, ProcessResidentStatusPublisher):
                # Stop the old status writer before another session may publish
                # to the same status target. Capture can keep draining separately.
                status_publisher.finish(report=report if caught is None else None, error=caught, timeout_s=.1)
            else:
                status_publisher.finish(report=report if caught is None else None, error=caught)
        except Exception as exc:
            status_error = status_error or exc
        status_quiesced = (status_publisher.quiesced if isinstance(status_publisher, ProcessResidentStatusPublisher)
                           else status_error is None)
        if resources_released is not None and (hardware_released or report is not None and caught is None) and status_quiesced:
            # run_hardware returns after its finally closes all input/drive ports;
            # command ingress is closed above. A failed close never reaches here.
            try:
                resources_released()
            except OSError as exc:
                status_error = status_error or exc
        capture_finalization_error = None
        if capture_session is not None:
            try:
                capture_session.finalize(report, error=caught)
            except BaseException as exc:
                capture_finalization_error = exc
        # Canonical shutdown and passive cleanup have completed. Formatting or
        # flushing diagnostics here cannot stall a control tick or recovery.
        if capture_error is not None:
            print(f"capture disabled: {type(capture_error).__name__}:{capture_error}", file=sys.stderr, flush=True)
        if status_error is not None:
            print(f"status observation disabled: {type(status_error).__name__}:{status_error}", file=sys.stderr, flush=True)
        if capture_finalization_error is not None:
            exc = capture_finalization_error
            print(f"capture finalization failed: {type(exc).__name__}:{exc}", file=sys.stderr, flush=True)

    if caught is not None:
        raise caught
    assert report is not None
    return report


def load_resident_runtime_config(project_root: Path = PROJECT_ROOT) -> ResidentPhysicalRuntimeConfig:
    """Compatibility entrypoint delegated to the sole production resolver."""
    from r2b4_orchestration.config import ConfigResolver
    return ConfigResolver.for_project(project_root).resolve().runtime


def native_lidar_factory(
    sensors: NativeSensorHardwareConfig,
    serial_factory: Callable[..., object],
    lidar_config: NativeLidarPortConfig,
    affinity_config: RuntimeAffinityConfig | None = None,
) -> Callable[[Callable[[int], TimedPoseReference | None]], object]:
    """Close active LiDAR config once and return the sole production opener."""

    if not isinstance(sensors, NativeSensorHardwareConfig):
        raise TypeError("sensors must be NativeSensorHardwareConfig")
    if not callable(serial_factory):
        raise TypeError("serial_factory must be callable")
    if affinity_config is not None and not isinstance(
        affinity_config, RuntimeAffinityConfig
    ):
        raise TypeError("affinity_config must be RuntimeAffinityConfig or None")
    affinity = affinity_config or RuntimeAffinityConfig(enabled=False)
    if not isinstance(lidar_config, NativeLidarPortConfig):
        raise TypeError("lidar_config must be resolved NativeLidarPortConfig")
    if lidar_config.danger_zone_m != sensors.lidar_danger_zone_m:
        raise ValueError("LiDAR safety config mismatch")

    def open_lidar(
        pose_provider: Callable[[int], TimedPoseReference | None],
    ) -> object:
        with temporary_current_affinity(
            affinity.lidar_owner_cpus if affinity.enabled else None,
            role="lidar",
            strict=affinity.strict,
        ):
            return open_native_lidar_port(
                lidar_config, pose_provider, serial_factory,
                matcher_cpus=affinity.lidar_matcher_cpus if affinity.enabled else None,
                strict_affinity=affinity.strict,
            )

    return open_lidar


def process_lidar_factory(
    sensors: NativeSensorHardwareConfig,
    lidar_config: NativeLidarPortConfig,
    affinity_config: RuntimeAffinityConfig | None = None,
    *,
    process_config=None,
) -> Callable[[Callable[[int], TimedPoseReference | None]], object]:
    """Close LiDAR config in parent and move serial/driver ownership to child."""

    if not isinstance(sensors, NativeSensorHardwareConfig):
        raise TypeError("sensors must be NativeSensorHardwareConfig")
    if affinity_config is not None and not isinstance(
        affinity_config, RuntimeAffinityConfig
    ):
        raise TypeError("affinity_config must be RuntimeAffinityConfig or None")
    affinity = affinity_config or RuntimeAffinityConfig(enabled=False)
    if not isinstance(lidar_config, NativeLidarPortConfig):
        raise TypeError("lidar_config must be resolved NativeLidarPortConfig")
    if lidar_config.danger_zone_m != sensors.lidar_danger_zone_m:
        raise ValueError("LiDAR safety config mismatch")

    def open_lidar(
        pose_provider: Callable[[int], TimedPoseReference | None],
    ) -> object:
        return open_process_lidar_port(
            lidar_config,
            pose_provider,
            process_config=process_config,
            worker_cpus=(affinity.lidar_owner_cpus if affinity.enabled else None),
            matcher_cpus=(affinity.lidar_matcher_cpus if affinity.enabled else None),
            strict_affinity=(affinity.strict if affinity.enabled else False),
            control_minimum_range_m=sensors.inputs.lidar_source.local_perception_min_range_m,
            control_maximum_range_m=sensors.inputs.lidar_source.local_perception_max_range_m,
            control_maximum_points=sensors.inputs.lidar_source.local_perception_max_points,
        )

    return open_lidar


def _runtime_owned_path(value: str | None, project_root: Path, *, filename: str | None = None) -> Path:
    if filename is not None:
        from v3.live_io_paths import runtime_mailbox_path
        return runtime_mailbox_path(value, project_root, filename=filename)
    if (project_root / "runtime").is_symlink():
        raise ValueError("canonical runtime directory must not be a symlink")
    path = Path(value)
    if not path.is_absolute():
        path = project_root / path
    path = path.resolve(strict=False)
    try:
        path.relative_to((project_root / "runtime").resolve())
    except ValueError as exc:
        raise ValueError("process paths must stay below the canonical runtime directory") from exc
    return path


def _capture_configuration(resolved) -> dict[str, object]:
    from r2b4_orchestration.config import ResolvedRobotConfig
    if not isinstance(resolved, ResolvedRobotConfig):
        raise TypeError("capture requires the immutable resolved robot snapshot")
    result = {"resolved_robot": resolved, "snapshot_id": resolved.snapshot_id}
    control = resolved.runtime.composition.live_control.control
    if control.navigation.full_nav2_enabled:
        from v3.composition.native_control import core_config_from_native
        result["motion_core"] = core_config_from_native(control)
    return result


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run the native resident V3 robot process")
    parser.add_argument("--approval", required=True)
    parser.add_argument("--command-path")
    parser.add_argument("--status-path")
    parser.add_argument("--release-fd", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--capture-path", help="new .mcap authority capture path")
    parser.add_argument("--capture-max-session-records", type=int, default=1_000_000)
    parser.add_argument("--capture-max-session-bytes", type=int, default=4 * 1024**3)
    parser.add_argument("--capture-pre-event-ns", type=int, default=5_000_000_000)
    parser.add_argument("--capture-post-event-ns", type=int, default=2_000_000_000)
    parser.add_argument("--capture-ingress-capacity", type=int, default=256)
    parser.add_argument(
        "--capture-hz", type=int, choices=CAPTURE_HZ_VALUES, default=DEFAULT_CAPTURE_HZ
    )
    parser.add_argument("--capture-max-ticks", type=int, default=512)
    parser.add_argument("--capture-max-bytes", type=int, default=64 * 1024 * 1024)
    parser.add_argument("--capture-max-raw-scans", type=int, default=64)
    parser.add_argument("--capture-max-raw-points", type=int, default=4_096)
    parser.add_argument(
        "--capture-mode",
        choices=("triggered", "append_only"),
        default="append_only",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    if args.approval != RESIDENT_PHYSICAL_RUN_APPROVAL:
        print(
            json.dumps(
                {
                    "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
                    "status": "ERROR",
                    "error": "explicit native resident V3 approval is required",
                },
                sort_keys=True,
            )
        )
        return 2

    stop = SignalStop()
    capture_trigger = SignalCaptureTrigger()
    old_handlers = {
        signum: signal.signal(signum, stop.handle)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    if args.capture_path is not None:
        old_handlers[signal.SIGUSR1] = signal.signal(
            signal.SIGUSR1,
            capture_trigger.handle,
        )
    try:
        command_path = _runtime_owned_path(args.command_path, PROJECT_ROOT, filename="v3_command.json")
        status_path = _runtime_owned_path(args.status_path, PROJECT_ROOT, filename="v3_status.json")
        capture_path = (
            _runtime_owned_path(args.capture_path, PROJECT_ROOT)
            if args.capture_path is not None
            else None
        )
        process_paths = [command_path, status_path]
        if capture_path is not None:
            process_paths.append(capture_path)
        if len(set(process_paths)) != len(process_paths):
            raise ValueError("command, status and capture paths must differ")
        from r2b4_orchestration.config import ConfigResolver
        resolved = ConfigResolver.for_project(PROJECT_ROOT).resolve()
        if resolved.lidar.global_backend == "slam_toolbox":
            from tools.slam_toolbox import _paths as slam_paths, _selection, with_initial_map_pose
            selected_map = _selection(slam_paths(PROJECT_ROOT))
            if selected_map is not None:
                resolved = with_initial_map_pose(resolved, selected_map["initial_pose"])
        runtime_config = resolved.runtime
        affinity_config = resolved.affinity
        from multiprocessing import resource_tracker
        with temporary_current_affinity(
            affinity_config.runtime_background_cpus if affinity_config.enabled else None,
            role="resource-tracker", strict=affinity_config.strict,
        ):
            resource_tracker.ensure_running()
        command_gateway = AsyncResidentCommandGateway(
            ResidentCommandMailboxConfig.from_policy(command_path, resolved.edges.command_ingress),
            reader_poll_s=resolved.edges.command_ingress.reader_poll_s,
            reader_stop_timeout_s=resolved.edges.command_ingress.reader_stop_timeout_s,
            worker_cpus=(affinity_config.command_cpus if affinity_config.enabled else None),
            strict_affinity=(affinity_config.strict if affinity_config.enabled else False),
        )
        # P0_CONTROL_PROCESS_ISOLATION_20260920: status formatting/I/O is out-of-process.
        status_publisher = ProcessResidentStatusPublisher(
            ResidentStatusConfig(path=status_path, effective_config=resolved),
            worker_cpus=(affinity_config.status_cpus if affinity_config.enabled else None),
            strict_affinity=(affinity_config.strict if affinity_config.enabled else False),
        )
        capture_session = (
            ProcessMcapCaptureSession(
                capture_path.stem,
                capture_path,
                configuration=_capture_configuration(resolved),
                metadata={
                    "runtime": "v3_process_runtime",
                    "command_gateway": "AtomicResidentCommandGateway",
                    "monotonic_boot_id": hri_clock_epoch(),
                    "runtime_affinity": affinity_config.as_dict(),
                },
                capacity=args.capture_ingress_capacity,
                config=McapCaptureConfig(
                    pre_event_ns=args.capture_pre_event_ns,
                    post_event_ns=args.capture_post_event_ns,
                    max_tick_count=args.capture_max_ticks,
                    max_byte_capacity=args.capture_max_bytes,
                    max_raw_lidar_scans=args.capture_max_raw_scans,
                    max_raw_lidar_points_per_scan=args.capture_max_raw_points,
                    max_session_records=args.capture_max_session_records,
                    max_session_bytes=args.capture_max_session_bytes,
                    mode=args.capture_mode,
                    raw_lidar_requested=False,
                    tick_sample_hz=args.capture_hz,
                    navigation_map_hz=0,
                ),
                project_root=PROJECT_ROOT,
                worker_cpus=(
                    affinity_config.capture_cpus if affinity_config.enabled else None
                ),
                strict_affinity=(
                    affinity_config.strict if affinity_config.enabled else False
                ),
            )
            if capture_path is not None
            else None
        )

        from v3.pico_config import PicoDriveConfig
        gpio_backend=None
        if not isinstance(runtime_config.composition.motor_output,PicoDriveConfig):
            import lgpio
            gpio_backend=lgpio
        import smbus2

        if runtime_config.sensor_inputs is None:
            raise ValueError("resident runtime did not close native sensor inputs")
        # P0_CONTROL_PROCESS_ISOLATION_20260920: serial/driver/pump live in child.
        open_lidar = process_lidar_factory(
            runtime_config.sensor_inputs,
            resolved.lidar,
            process_config=resolved.edges.lidar_process,
            affinity_config=affinity_config,
        )
        open_imu_device = partial(
            ProcessBno055Device,
            open_bus=smbus2.SMBus,
            process_config=resolved.edges.imu_process,
            worker_cpus=(affinity_config.imu_cpus if affinity_config.enabled else None),
            strict_affinity=(affinity_config.strict if affinity_config.enabled else False),
        )

        report = run_v3_resident_process(
            gpio_backend,
            smbus2.SMBus,
            open_lidar,
            gpio_backend,
            command_gateway,
            runtime_config,
            status_publisher,
            approval=args.approval,
            stop_requested=stop,
            capture_session=capture_session,
            capture_trigger_requested=(
                capture_trigger.consume if capture_session is not None else None
            ),
            affinity_config=affinity_config,
            open_imu_device=open_imu_device,
            capture_hz=args.capture_hz,
            runtime_edges=resolved.edges,
            peripheral_config_id=resolved.snapshot_id,
            resources_released=(None if args.release_fd is None
                else lambda: os.write(args.release_fd, b"R")),
        )
        output = report.as_dict()
        print(json.dumps(output, sort_keys=True))
        return report.status or 1
        return report.status
    except Exception as exc:
        causes = []
        cause = exc.__cause__
        while cause is not None and len(causes) < 4:
            causes.append(f"{type(cause).__name__}:{cause}"[:256])
            cause = cause.__cause__
        print(
            json.dumps(
                {
                    "schema": RESIDENT_PROCESS_STATUS_SCHEMA,
                    "status": "ERROR",
                    "error_type": type(exc).__name__,
                    "error": str(exc),
                    "error_causes": causes,
                },
                sort_keys=True,
            )
        )
        return 1
    finally:
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = [
    "AsyncResidentStatusPublisher",
    "PROJECT_ROOT",
    "RESIDENT_PROCESS_STATUS_SCHEMA",
    "ResidentStatusConfig",
    "SignalCaptureTrigger",
    "SignalStop",
    "TriggeredCaptureSession",
    "McapCaptureSession",
    "ProcessMcapCaptureSession",
    "ProcessResidentStatusPublisher",
    "_PassiveCaptureSession",
    "_capture_configuration",
    "load_resident_runtime_config",
    "main",
    "native_lidar_factory",
    "process_lidar_factory",
    "run_v3_resident_process",
]
