"""Explicit finite hardware ownership for V3 measurement and bounded control."""

from __future__ import annotations

from bisect import bisect_left
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Protocol

from v3.adapters.bno055_device import (
    Bno055RegisterBus,
    NativeBno055Device,
    NativeBno055DeviceConfig,
)
from v3.adapters.bno055_imu import Bno055SamplePort
from v3.adapters.gpio_counter import GpioCounterBackend
from v3.adapters.gpio_motor import PwmGpioBackend
from v3.adapters.latest_lidar import LatestMatcherResultPort
from v3.adapters.native_lidar_port import TimedPoseReference
from r2b4_perception.person_detection import PersonDetectionPort
from v3.adapters.person_photo_evidence import PersonPhotoEvidenceRecorder
from v3.adapters.async_person_photo_evidence import AsyncPersonPhotoEvidenceRecorder
from v3.composition.live_inputs import (
    LiveInputComposition,
    LiveInputCompositionConfig,
)
from v3.adapters.recovering_l6_planner import RecoveringTrajectoryRolloutBackend
from v3.adapters.l6_planner_process import ProcessTrajectoryRolloutBackend
from v3.adapters.nav2_navigation import Nav2NavigationClient
from v3.adapters.process_encoder_backend import ProcessEncoderSource
from v3.adapters.process_vision_port import ProcessVisionPort, UnavailableVisionPort
from v3.composition.native_sensor_inputs import (
    NativeSensorHardwareConfig,
    NativeSensorInputOwner,
)
from v3.contracts import (
    AcquisitionFrame,
    DeviceHealthState,
    AdmittedFrame,
    LifecycleState,
    MissionIntent,
    MissionLifecycle,
    CommandMode,
    NavigationPlan,
    NavigationStatus,
    SafetyDecision,
    RobotEstimate,
    QualityState,
    LOCAL_FRAME_ID,
    TickContext,
)
from v3.engine import TickResult
from v3.execution import CaptureRecord
from v3.ports import CommandGateway
from v3.pico_config import PicoDriveConfig
from v3.runtime_performance import (
    RuntimeAffinityConfig,
)
from v3.device_health_policy import (
    PRODUCTION_CRITICAL_DEVICE_IDS,
    critical_devices_ready,
)
from v3_bounded_runtime import (
    BoundedPhysicalRuntimeConfig,
    RUN_OK,
    run_owned_bounded_physical_control,
)
from v3_runtime import (
    ResidentPhysicalRuntimeConfig,
    ResidentRuntimeReport,
    run_owned_resident_physical_control,
)


PHYSICAL_RUN_APPROVAL = "raised-stand-bounded-v3"
RESIDENT_PHYSICAL_RUN_APPROVAL = "native-resident-v3"
POSE_HISTORY_CAPACITY = 64


class ImuBusFactory(Protocol):
    def __call__(self, bus_number: int) -> Bno055RegisterBus: ...


class LidarPortFactory(Protocol):
    def __call__(
        self,
        pose_provider: Callable[[int], TimedPoseReference | None],
    ) -> LatestMatcherResultPort: ...


def _positive_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _clock_value(
    monotonic_ns: Callable[[], int],
    previous_ns: int | None,
) -> int:
    value = monotonic_ns()
    if not isinstance(value, int) or isinstance(value, bool) or value < 0:
        raise ValueError("monotonic_ns must return a non-negative integer")
    if previous_ns is not None and value < previous_ns:
        raise RuntimeError("monotonic clock moved backwards")
    return value


def _stop_value(stop_requested: Callable[[], bool]) -> bool:
    value = stop_requested()
    if type(value) is not bool:
        raise TypeError("stop_requested must return bool")
    return value


@dataclass(frozen=True, slots=True)
class FiniteSensorMeasurementConfig:
    """One zero-output sample schedule and its complete native input config."""

    sensors: NativeSensorHardwareConfig
    live_inputs: LiveInputCompositionConfig
    tick_count: int
    tick_period_ns: int

    def __post_init__(self) -> None:
        if not isinstance(self.sensors, NativeSensorHardwareConfig):
            raise TypeError("sensors must be NativeSensorHardwareConfig")
        if not isinstance(self.live_inputs, LiveInputCompositionConfig):
            raise TypeError("live_inputs must be LiveInputCompositionConfig")
        _positive_int(self.tick_count, "tick_count")
        period_ns = _positive_int(self.tick_period_ns, "tick_period_ns")
        if period_ns > self.live_inputs.admission.max_sample_age_ns:
            raise ValueError("tick_period_ns cannot exceed the admission freshness bound")

    @classmethod
    def from_runtime(
        cls,
        runtime: BoundedPhysicalRuntimeConfig,
        *,
        tick_count: int,
    ) -> FiniteSensorMeasurementConfig:
        if not isinstance(runtime, BoundedPhysicalRuntimeConfig):
            raise TypeError("runtime must be BoundedPhysicalRuntimeConfig")
        if runtime.sensor_inputs is None:
            raise ValueError("runtime config does not close native sensor inputs")
        return cls(
            sensors=runtime.sensor_inputs,
            live_inputs=LiveInputCompositionConfig(
                estimation=runtime.composition.live_control.control.estimation,
            ),
            tick_count=tick_count,
            tick_period_ns=runtime.tick_period_ns,
        )


def _layer_output(result: TickResult, layer: str) -> object | None:
    for record in result.trace.layers:
        if record.layer == layer:
            return record.output
    return None


@dataclass(frozen=True, slots=True)
class SensorMeasurementReport:
    """Immutable results of one finite, zero-output hardware session."""

    ticks: tuple[TickResult, ...]
    operator_stopped: bool

    def __post_init__(self) -> None:
        if type(self.operator_stopped) is not bool:
            raise TypeError("operator_stopped must be bool")
        if any(not isinstance(item, TickResult) for item in self.ticks):
            raise TypeError("ticks must contain TickResult values")

    @property
    def healthy_tick_count(self) -> int:
        total = 0
        for result in self.ticks:
            acquisition = _layer_output(result, "L1")
            if (
                isinstance(acquisition, AcquisitionFrame)
                and acquisition.io_health
                and critical_devices_ready(
                    acquisition.io_health,
                    PRODUCTION_CRITICAL_DEVICE_IDS,
                )
            ):
                total += 1
        return total

    @property
    def l3_estimates(self) -> tuple[RobotEstimate, ...]:
        return tuple(
            estimate
            for result in self.ticks
            if isinstance((estimate := _layer_output(result, "L3")), RobotEstimate)
        )

    @property
    def fault_tick_count(self) -> int:
        return sum(result.trace.fault_layer is not None for result in self.ticks)

    @property
    def all_commits_zero(self) -> bool:
        return all(
            not result.final_actuation.enabled
            and result.final_actuation.left_output == 0.0
            and result.final_actuation.right_output == 0.0
            for result in self.ticks
        )


@dataclass(frozen=True, slots=True)
class NativePoseFeedbackCheckpoint:
    """Complete bounded hardware-edge pose history for deterministic restore."""

    frame_id: str
    capacity: int
    poses: tuple[TimedPoseReference, ...]


class NativePoseFeedback:
    """Own a bounded history of completed L3 poses for scan-time lookup."""

    __slots__ = ("_capacity", "_frame_id", "_lock", "_poses")

    def __init__(
        self,
        frame_id: str,
        capacity: int = POSE_HISTORY_CAPACITY,
    ) -> None:
        if not isinstance(frame_id, str) or not frame_id:
            raise ValueError("frame_id must be non-empty")
        if (
            not isinstance(capacity, int)
            or isinstance(capacity, bool)
            or capacity < 2
        ):
            raise ValueError("capacity must be an integer of at least two")
        self._frame_id = frame_id
        self._capacity = capacity
        self._lock = threading.Lock()
        self._poses: list[TimedPoseReference] = []

    @property
    def capacity(self) -> int:
        return self._capacity

    def __call__(self, monotonic_ns: int) -> TimedPoseReference | None:
        return self.lookup(monotonic_ns)

    def lookup(self, monotonic_ns: int) -> TimedPoseReference | None:
        if (
            not isinstance(monotonic_ns, int)
            or isinstance(monotonic_ns, bool)
            or monotonic_ns < 0
        ):
            raise ValueError("monotonic_ns must be a non-negative integer")
        with self._lock:
            poses = tuple(self._poses)
        if (
            not poses
            or monotonic_ns < poses[0].monotonic_ns
            or monotonic_ns > poses[-1].monotonic_ns
        ):
            return None
        index = bisect_left(
            tuple(item.monotonic_ns for item in poses),
            monotonic_ns,
        )
        if index < len(poses) and poses[index].monotonic_ns == monotonic_ns:
            return poses[index]
        before = poses[index - 1]
        after = poses[index]
        fraction = (monotonic_ns - before.monotonic_ns) / (
            after.monotonic_ns - before.monotonic_ns
        )
        yaw_delta = math.atan2(
            math.sin(after.yaw_rad - before.yaw_rad),
            math.cos(after.yaw_rad - before.yaw_rad),
        )
        yaw = before.yaw_rad + fraction * yaw_delta
        return TimedPoseReference(
            monotonic_ns=monotonic_ns,
            x_m=before.x_m + fraction * (after.x_m - before.x_m),
            y_m=before.y_m + fraction * (after.y_m - before.y_m),
            yaw_rad=math.atan2(math.sin(yaw), math.cos(yaw)),
        )

    def publish(self, estimate: RobotEstimate) -> None:
        if not isinstance(estimate, RobotEstimate):
            raise TypeError("estimate must be RobotEstimate")
        if estimate.frame_id != self._frame_id:
            raise ValueError("estimate pose frame does not match matcher feedback frame")
        pose = TimedPoseReference(
            estimate.local_state_monotonic_ns if estimate.local_state_monotonic_ns is not None else estimate.context.monotonic_ns,
            estimate.x_m,
            estimate.y_m,
            estimate.yaw_rad,
        )
        with self._lock:
            if self._poses and pose.monotonic_ns <= self._poses[-1].monotonic_ns:
                if estimate.local_state_monotonic_ns is not None:
                    return
                raise ValueError("pose feedback timestamps must increase monotonically")
            self._poses.append(pose)
            if len(self._poses) > self._capacity:
                del self._poses[: len(self._poses) - self._capacity]

    def checkpoint(self) -> NativePoseFeedbackCheckpoint:
        with self._lock:
            return NativePoseFeedbackCheckpoint(
                self._frame_id,
                self._capacity,
                tuple(self._poses),
            )

    def restore(self, checkpoint: NativePoseFeedbackCheckpoint) -> None:
        if not isinstance(checkpoint, NativePoseFeedbackCheckpoint):
            raise TypeError("checkpoint must be NativePoseFeedbackCheckpoint")
        if checkpoint.frame_id != self._frame_id:
            raise ValueError("pose feedback checkpoint frame does not match owner")
        if checkpoint.capacity != self._capacity:
            raise ValueError("pose feedback checkpoint capacity does not match owner")
        if len(checkpoint.poses) > self._capacity or any(
            not isinstance(item, TimedPoseReference) for item in checkpoint.poses
        ):
            raise ValueError("pose feedback checkpoint contains invalid poses")
        timestamps = tuple(item.monotonic_ns for item in checkpoint.poses)
        if any(
            current <= previous
            for previous, current in zip(timestamps, timestamps[1:])
        ):
            raise ValueError("pose feedback checkpoint timestamps must increase")
        with self._lock:
            self._poses = list(checkpoint.poses)


class NativeHardwareSensorOwner:
    """Own core sensors and consume the independent vision capability."""

    # P0_CONTROL_PROCESS_ISOLATION_20260920: retain port only for tiny pose-ring publication.
    __slots__ = (
        "_external_following",
        "_closed",
        "_inputs",
        "_lidar_port",
        "_person_evidence",
        "_pose_feedback",
        "_vision_port",
        "_vision_terminal_mission_id",
        "_external_localization",
        "_last_local_state_ns",
    )

    def __init__(
        self,
        counter_gpio_backend: GpioCounterBackend,
        open_imu_bus: ImuBusFactory,
        open_lidar_port: LidarPortFactory,
        config: NativeSensorHardwareConfig,
        *,
        open_vision_port: Callable[..., object] = ProcessVisionPort,
        project_root: Path | None = None,
        open_imu_device: Callable[[NativeBno055DeviceConfig], Bno055SamplePort] | None = None,
        affinity_config: RuntimeAffinityConfig | None = None,
        runtime_edges=None,
        encoder_source=None,
        local_provider="native",
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if not isinstance(config, NativeSensorHardwareConfig):
            raise TypeError("config must be NativeSensorHardwareConfig")
        if affinity_config is not None and not isinstance(
            affinity_config, RuntimeAffinityConfig
        ):
            raise TypeError("affinity_config must be RuntimeAffinityConfig or None")
        self._external_following = runtime_edges is not None and runtime_edges.nav2_navigation is not None
        affinity = affinity_config or RuntimeAffinityConfig(enabled=False)
        for callback, name in (
            (open_imu_bus, "open_imu_bus"),
            (open_lidar_port, "open_lidar_port"),
            (open_vision_port, "open_vision_port"),
            (monotonic_ns, "monotonic_ns"),
            (sleep, "sleep"),
        ):
            if not callable(callback):
                raise TypeError(f"{name} must be callable")

        bus: Bno055RegisterBus | None = None
        imu: Bno055SamplePort | None = None
        lidar: LatestMatcherResultPort | None = None
        camera: object | None = None
        person_detection_port: PersonDetectionPort | None = None
        person_evidence: AsyncPersonPhotoEvidenceRecorder | None = None
        inputs: NativeSensorInputOwner | None = None
        encoder_source_override = encoder_source
        pose_feedback = NativePoseFeedback(config.inputs.lidar_source.pose_frame_id, **({"capacity": runtime_edges.pose_history_capacity} if runtime_edges is not None else {}))
        try:
            if open_imu_device is not None:
                imu = open_imu_device(config.imu_device)
            else:
                bus = open_imu_bus(config.imu_device.bus_number)
                imu = NativeBno055Device(
                    bus, config.imu_device, monotonic_ns=monotonic_ns, sleep=sleep,
                )
                imu.initialize()
            lidar = open_lidar_port(pose_feedback)

            # CONTROL_PROCESS_STERILE_1: the concrete production lgpio owner,
            # callbacks and velocity backend live in a separate interpreter.
            if encoder_source_override is None and getattr(counter_gpio_backend, "__name__", "") == "lgpio":
                encoder_source_override = ProcessEncoderSource(
                    config.inputs.encoder_counter,
                    config.inputs.encoder_backend,
                    config.inputs.encoder_source,
                    **({"process_config": runtime_edges.encoder_process} if runtime_edges is not None else {}),
                    worker_cpus=(affinity.encoder_cpus if affinity.enabled else None),
                    strict_affinity=(affinity.strict if affinity.enabled else False),
                )

            # This client starts idle. Only an active vision mission creates a
            # demand on the independent owner; V3 never owns a camera process.
            if config.camera_device is not None:
                try:
                    camera = open_vision_port(
                        config.camera_device,
                        config.person_detection_backend,
                        camera_geometry=config.camera_geometry,
                        root=project_root or Path(__file__).resolve().parent,
                        worker_cpus=(affinity.vision_cpus if affinity.enabled else None),
                        strict_affinity=(affinity.strict if affinity.enabled else False),
                    )
                except Exception as exc:
                    camera = UnavailableVisionPort(f"{type(exc).__name__}:{exc}")
                if config.person_detection_backend is not None:
                    person_detection_port = camera  # type: ignore[assignment]

            if config.person_detection_backend is not None:
                assert config.inputs.person_detection_source is not None
                if config.person_photo_evidence is not None:
                    person_evidence = AsyncPersonPhotoEvidenceRecorder(
                        PersonPhotoEvidenceRecorder(
                            camera,
                            config.person_photo_evidence,
                            source_device_id=(
                                config.inputs.person_detection_source.device_id
                            ),
                        ),
                        worker_cpus=affinity.vision_cpus if affinity.enabled else None,
                        strict_affinity=affinity.strict,
                    )

            inputs = NativeSensorInputOwner(
                counter_gpio_backend,
                imu,
                lidar,
                config.inputs,
                camera_port=camera,  # type: ignore[arg-type]
                person_detection_port=person_detection_port,
                encoder_source=encoder_source_override,
            )
        except Exception:
            if person_evidence is not None:
                person_evidence.close()
            if inputs is not None:
                inputs.close()
            else:
                if person_detection_port is not None:
                    try:
                        person_detection_port.stop()
                    except Exception:
                        pass
                if camera is not None:
                    try:
                        camera.stop()
                    except Exception:
                        pass
                if encoder_source_override is not None:
                    try:
                        encoder_source_override.close()
                    except Exception:
                        pass
                if lidar is not None:
                    try:
                        lidar.stop()
                    except Exception:
                        pass
                if imu is not None:
                    try:
                        imu.close()
                    except Exception:
                        pass
                elif bus is not None:
                    try:
                        bus.close()
                    except Exception:
                        pass
            raise
        assert lidar is not None
        self._inputs = inputs
        self._external_localization = local_provider == "robot_localization"
        self._last_local_state_ns = None
        self._lidar_port = lidar
        self._pose_feedback = pose_feedback
        self._person_evidence = person_evidence
        self._vision_port = camera
        self._vision_terminal_mission_id: str | None = None
        self._closed = False

    @property
    def inputs(self) -> NativeSensorInputOwner:
        return self._inputs

    @property
    def slam_odometry_source_identity(self):
        return getattr(self._lidar_port, "slam_odometry_source_identity", None)

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def pose_feedback(self) -> NativePoseFeedback:
        return self._pose_feedback

    def publish_tick_result(self, result: TickResult) -> None:
        if not isinstance(result, TickResult):
            raise TypeError("result must be TickResult")
        estimate = _layer_output(result, "L3")
        if isinstance(estimate, RobotEstimate):
            state_ns = estimate.local_state_monotonic_ns
            new_pose = (not self._external_localization or (state_ns is not None
                and (self._last_local_state_ns is None or state_ns > self._last_local_state_ns)))
            if new_pose:
                self._pose_feedback.publish(estimate)
                self._last_local_state_ns = state_ns
            publish_pose_reference = getattr(
                self._lidar_port,
                "publish_pose_reference",
                None,
            )
            if new_pose and callable(publish_pose_reference):
                # SLAM scan alignment uses continuous local odometry. Global
                # map corrections must never become apparent motion within a
                # scan. The native scan-to-map matcher retains its map prior.
                lidar_config = getattr(self._lidar_port, "config", None)
                scan_estimate = (
                    estimate.in_local_frame()
                    if getattr(lidar_config, "global_backend", None) == "slam_toolbox"
                    else estimate
                )
                publish_pose_reference(
                    TimedPoseReference(
                        scan_estimate.local_state_monotonic_ns if scan_estimate.local_state_monotonic_ns is not None else scan_estimate.context.monotonic_ns,
                        scan_estimate.x_m,
                        scan_estimate.y_m,
                        scan_estimate.yaw_rad,
                        generation=(estimate.localization_quality.generation
                                    if scan_estimate.frame_id == LOCAL_FRAME_ID else None),
                        local_translation_valid=((scan_estimate.local_odometry_valid
                            if scan_estimate.local_odometry_valid is not None
                            else estimate.localization_quality.local_translation == QualityState.GOOD)
                            and estimate.localization_quality.local_pose_continuous
                            and not estimate.localization_quality.pose_discontinuity),
                        heading_valid=((scan_estimate.local_odometry_valid
                            if scan_estimate.local_odometry_valid is not None
                            else estimate.localization_quality.heading == QualityState.GOOD)
                            and estimate.localization_quality.local_pose_continuous
                            and not estimate.localization_quality.pose_discontinuity),
                    )
                )
            publish_slam_odometry = getattr(self._lidar_port, "publish_slam_odometry", None)
            if new_pose and callable(publish_slam_odometry):
                publish_slam_odometry(estimate)
        admitted = _layer_output(result, "L2")
        mission = _layer_output(result, "L5")
        navigation = _layer_output(result, "L6")
        active_vision = bool(
            isinstance(mission, MissionIntent)
            and mission.lifecycle is MissionLifecycle.ACTIVE
            and mission.mode in {CommandMode.FACE_PERSON, CommandMode.FOLLOW_PERSON}
            and not self._external_following
            and result.trace.fault_layer is None
            and result.final_actuation.safety_decision is not SafetyDecision.FAULT
        )
        if active_vision and isinstance(mission, MissionIntent):
            if isinstance(navigation, NavigationPlan) and (
                navigation.status is NavigationStatus.COMPLETE
                or navigation.reason in {"PERSON_TARGET_LOST", "PERSON_CAPABILITY_FAILED"}
            ):
                self._vision_terminal_mission_id = mission.mission_id
            active_vision = mission.mission_id != self._vision_terminal_mission_id
        else:
            self._vision_terminal_mission_id = None
        set_demand = getattr(self._vision_port, "set_person_detection_demand", None)
        if callable(set_demand):
            set_demand(active_vision)
        if (
            self._person_evidence is not None
            and isinstance(admitted, AdmittedFrame)
            and isinstance(mission, MissionIntent)
        ):
            self._person_evidence.observe(admitted, mission)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._person_evidence is not None:
            self._person_evidence.close()
        self._inputs.close()


def run_finite_sensor_measurement(
    counter_gpio_backend: GpioCounterBackend,
    open_imu_bus: ImuBusFactory,
    open_lidar_port: LidarPortFactory,
    config: FiniteSensorMeasurementConfig,
    *,
    stop_requested: Callable[[], bool],
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
    sleep: Callable[[float], None] = time.sleep,
) -> SensorMeasurementReport:
    """Run L0-L12 in fixed IDLE with a zero-only sink and close all devices."""

    if not isinstance(config, FiniteSensorMeasurementConfig):
        raise TypeError("config must be FiniteSensorMeasurementConfig")
    for callback, name in (
        (open_imu_bus, "open_imu_bus"),
        (open_lidar_port, "open_lidar_port"),
        (stop_requested, "stop_requested"),
        (monotonic_ns, "monotonic_ns"),
        (sleep, "sleep"),
    ):
        if not callable(callback):
            raise TypeError(f"{name} must be callable")
    if _stop_value(stop_requested):
        return SensorMeasurementReport((), True)

    first_deadline_ns = _clock_value(monotonic_ns, None)
    owner = NativeHardwareSensorOwner(
        counter_gpio_backend,
        open_imu_bus,
        open_lidar_port,
        config.sensors,
        monotonic_ns=monotonic_ns,
        sleep=sleep,
    )
    results: list[TickResult] = []
    operator_stopped = False
    previous_clock_ns = first_deadline_ns
    previous_tick_ns: int | None = None
    next_deadline_ns = first_deadline_ns
    try:
        runtime = LiveInputComposition(
            *owner.inputs.sources,
            config.live_inputs,
            auxiliary_sources=owner.inputs.auxiliary_sources,
        )
        for tick_id in range(config.tick_count):
            if tick_id > 0 and _stop_value(stop_requested):
                operator_stopped = True
                break
            now_ns = _clock_value(monotonic_ns, previous_clock_ns)
            previous_clock_ns = now_ns
            while now_ns < next_deadline_ns:
                sleep((next_deadline_ns - now_ns) / 1_000_000_000.0)
                if _stop_value(stop_requested):
                    operator_stopped = True
                    break
                now_ns = _clock_value(monotonic_ns, previous_clock_ns)
                previous_clock_ns = now_ns
            if operator_stopped:
                break
            if previous_tick_ns is not None and now_ns <= previous_tick_ns:
                raise RuntimeError("monotonic clock did not advance between ticks")
            result = runtime.tick(TickContext(tick_id, now_ns))
            if (
                result.final_actuation.enabled
                or result.final_actuation.left_output != 0.0
                or result.final_actuation.right_output != 0.0
            ):
                raise RuntimeError("sensor measurement produced non-zero actuation")
            results.append(result)
            owner.publish_tick_result(result)
            previous_tick_ns = now_ns
            next_deadline_ns = max(
                next_deadline_ns + config.tick_period_ns,
                now_ns + 1,
            )
    finally:
        owner.close()
    return SensorMeasurementReport(tuple(results), operator_stopped)


def run_native_hardware_bounded_physical_control(
    counter_gpio_backend: GpioCounterBackend,
    open_imu_bus: ImuBusFactory,
    open_lidar_port: LidarPortFactory,
    motor_gpio_backend: PwmGpioBackend,
    config: BoundedPhysicalRuntimeConfig,
    *,
    approval: str,
    stop_requested: Callable[[], bool],
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
    sleep: Callable[[float], None] = time.sleep,
) -> int:
    """Enter only the existing bounded L12 writer path after explicit approval."""

    if approval != PHYSICAL_RUN_APPROVAL:
        raise PermissionError("explicit raised-stand bounded V3 approval is required")
    if not isinstance(config, BoundedPhysicalRuntimeConfig):
        raise TypeError("config must be BoundedPhysicalRuntimeConfig")
    if config.composition.live_control.control.estimation.local_provider == "robot_localization":
        raise ValueError("robot_localization uses the canonical resident multirate runtime")
    if config.sensor_inputs is None:
        raise ValueError("runtime config does not close native sensor inputs")
    for callback, name in (
        (open_imu_bus, "open_imu_bus"),
        (open_lidar_port, "open_lidar_port"),
        (stop_requested, "stop_requested"),
        (monotonic_ns, "monotonic_ns"),
        (sleep, "sleep"),
    ):
        if not callable(callback):
            raise TypeError(f"{name} must be callable")
    if _stop_value(stop_requested):
        return RUN_OK

    pico_drive = None
    if isinstance(config.composition.motor_output,PicoDriveConfig):
        from v3.adapters.pico_drive_config import runtime_drive_config
        from v3.adapters.pico_drive_process import PicoDriveProcess
        pico_config=config.composition.motor_output
        pico_drive=PicoDriveProcess(pico_config,config.sensor_inputs.inputs,
            runtime_drive_config(config,revision=pico_config.config_revision,timing=pico_config.timing))
        motor_gpio_backend=pico_drive
    try:
        owner = NativeHardwareSensorOwner(
            counter_gpio_backend,
            open_imu_bus,
            open_lidar_port,
            config.sensor_inputs,
            monotonic_ns=monotonic_ns,
            sleep=sleep,
            encoder_source=pico_drive.encoder_source if pico_drive is not None else None,
        )
    except BaseException:
        if pico_drive is not None:
            pico_drive.close()
        raise
    try:
        return run_owned_bounded_physical_control(
            owner.inputs,
            motor_gpio_backend,
            config,
            stop_requested=stop_requested,
            monotonic_ns=monotonic_ns,
            sleep=sleep,
            tick_observer=owner.publish_tick_result,
        )
    finally:
        try:
            owner.close()
        finally:
            if pico_drive is not None:
                pico_drive.close()


def run_native_hardware_resident_control(
    counter_gpio_backend: GpioCounterBackend,
    open_imu_bus: ImuBusFactory,
    open_lidar_port: LidarPortFactory,
    command_gateway: CommandGateway,
    motor_gpio_backend: PwmGpioBackend,
    config: ResidentPhysicalRuntimeConfig,
    *,
    approval: str,
    stop_requested: Callable[[], bool],
    monotonic_ns: Callable[[], int] = time.monotonic_ns,
    sleep: Callable[[float], None] = time.sleep,
    tick_observer: Callable[[TickResult], None] | None = None,
    readiness_observer: Callable[[TickResult, bool], None] | None = None,
    record_observer: Callable[[CaptureRecord], None] | None = None,
    record_observer_hz: int = 50,
    decision_observer: Callable[[CaptureRecord], None] | None = None,
    raw_lidar_observer: Callable[[object | None], None] | None = None,
    affinity_config: RuntimeAffinityConfig | None = None,
    enable_multirate_inputs: bool = True,
    open_imu_device: Callable[[NativeBno055DeviceConfig], Bno055SamplePort] | None = None,
    runtime_edges=None,
    peripheral_config_id: str | None = None,
    resource_release_observer: Callable[[], None] | None = None,
) -> ResidentRuntimeReport:
    """Own all hardware for one resident session behind an explicit cutover gate."""

    if approval != RESIDENT_PHYSICAL_RUN_APPROVAL:
        raise PermissionError("explicit native resident V3 approval is required")
    if not isinstance(config, ResidentPhysicalRuntimeConfig):
        raise TypeError("config must be ResidentPhysicalRuntimeConfig")
    for callback, name in (
        (open_imu_bus, "open_imu_bus"),
        (open_lidar_port, "open_lidar_port"),
        (stop_requested, "stop_requested"),
        (monotonic_ns, "monotonic_ns"),
        (sleep, "sleep"),
    ):
        if not callable(callback):
            raise TypeError(f"{name} must be callable")
    if not callable(getattr(command_gateway, "snapshot", None)):
        raise TypeError("command_gateway must provide a callable snapshot method")
    if tick_observer is not None and not callable(tick_observer):
        raise TypeError("tick_observer must be callable or None")
    if readiness_observer is not None and not callable(readiness_observer):
        raise TypeError("readiness_observer must be callable or None")
    if record_observer is not None and not callable(record_observer):
        raise TypeError("record_observer must be callable or None")
    if raw_lidar_observer is not None and not callable(raw_lidar_observer):
        raise TypeError("raw_lidar_observer must be callable or None")
    if affinity_config is not None and not isinstance(
        affinity_config, RuntimeAffinityConfig
    ):
        raise TypeError("affinity_config must be RuntimeAffinityConfig or None")
    if _stop_value(stop_requested):
        return ResidentRuntimeReport(
            status=RUN_OK,
            exit_reason="STOP_REQUESTED_BEFORE_START",
            tick_count=0,
            normal_tick_count=0,
            last_tick_id=None,
            final_lifecycle=LifecycleState.SHUTDOWN,
            final_safety_decision=None,
            final_reason=None,
            fault_layer=None,
            operator_stopped=True,
        )

    affinity = affinity_config or RuntimeAffinityConfig(enabled=False)
    estimation_config = config.composition.live_control.control.estimation
    independent_peripherals = (isinstance(config.composition.motor_output, PicoDriveConfig)
        and estimation_config.local_provider == "robot_localization"
        and config.composition.live_control.control.navigation.full_nav2_enabled)
    pico_drive = None
    if independent_peripherals:
        from r2b4_hardware.peripheral_client import NativePeripheralClient
        owner = NativePeripheralClient(Path(__file__).resolve().parent, motion=True,
                                       config_id=peripheral_config_id)
        pico_drive = motor_gpio_backend = owner
    else:
        if isinstance(config.composition.motor_output,PicoDriveConfig):
            from v3.adapters.pico_drive_config import runtime_drive_config
            from v3.adapters.pico_drive_process import PicoDriveProcess
            pico_config=config.composition.motor_output
            pico_drive=PicoDriveProcess(pico_config,config.sensor_inputs.inputs,
                runtime_drive_config(config,revision=pico_config.config_revision,timing=pico_config.timing))
            motor_gpio_backend=pico_drive
        try:
            owner = NativeHardwareSensorOwner(
                counter_gpio_backend, open_imu_bus, open_lidar_port, config.sensor_inputs,
                runtime_edges=runtime_edges, affinity_config=affinity_config,
                local_provider=estimation_config.local_provider, open_imu_device=open_imu_device,
                monotonic_ns=monotonic_ns, sleep=sleep,
                encoder_source=pico_drive.encoder_source if pico_drive is not None else None,
            )
        except BaseException:
            if pico_drive is not None:
                pico_drive.close()
            raise
    rollout_backend = None
    navigation_backend = None
    localization_source = None
    async_l6 = config.composition.live_control.control.async_l6
    try:
        if estimation_config.local_provider == "robot_localization" and not independent_peripherals:
            from v3.adapters.robot_localization import RobotLocalizationSource
            localization_source = RobotLocalizationSource(estimation_config)
        if config.composition.live_control.control.navigation.full_nav2_enabled:
            if runtime_edges is None or runtime_edges.nav2_navigation is None:
                raise ValueError("full Nav2 requires the navigation runtime edge")
            navigation_backend = Nav2NavigationClient(runtime_edges.nav2_navigation,
                odometry_source_identity=owner.slam_odometry_source_identity)
        elif async_l6.enabled:
            rollout_backend = RecoveringTrajectoryRolloutBackend(
                config.composition.live_control.control.navigation,
                **({"recovery_policy": runtime_edges.planner_recovery, "process_config": runtime_edges.planner_process} if runtime_edges is not None else {}),
                **({"backend_factory": partial(
                    ProcessTrajectoryRolloutBackend, nav2_config=runtime_edges.nav2_planner,
                )} if runtime_edges is not None and runtime_edges.nav2_planner is not None else {}),
                worker_cpus=(affinity.planner_cpus if affinity.enabled else None),
                strict_affinity=(affinity.strict if affinity.enabled else False),
            )
        def observe(result: TickResult) -> None:
            if not independent_peripherals:
                owner.publish_tick_result(result)
            if raw_lidar_observer is not None:
                raw_lidar_observer(owner.inputs.raw_lidar_snapshot())
            if tick_observer is not None:
                tick_observer(result)

        return run_owned_resident_physical_control(
            owner.inputs,
            command_gateway,
            motor_gpio_backend,
            config,
            stop_requested=stop_requested,
            monotonic_ns=monotonic_ns,
            sleep=sleep,
            tick_observer=observe,
            readiness_observer=readiness_observer,
            record_observer=record_observer,
            record_observer_hz=record_observer_hz,
            decision_observer=decision_observer,
            timing_enabled=True,
            trajectory_rollout_backend=rollout_backend,
            navigation_backend=navigation_backend,
            enable_multirate_inputs=enable_multirate_inputs,
            multirate_config=runtime_edges.multirate if runtime_edges is not None else None,
            input_affinity=affinity,
            localization_source=localization_source,
        )
    finally:
        try:
            try:
                if navigation_backend is not None:
                    navigation_backend.close()
            finally:
                if rollout_backend is not None:
                    rollout_backend.close()
        finally:
            try:
                try:
                    if localization_source is not None:
                        localization_source.close()
                finally:
                    owner.close()
            finally:
                if pico_drive is not None:
                    pico_drive.close()
        # Reached only if every cleanup above completed, including an error
        # unwinding the control loop. A failed close cannot acknowledge release.
        if resource_release_observer is not None:
            resource_release_observer()


__all__ = [
    "FiniteSensorMeasurementConfig",
    "NativeHardwareSensorOwner",
    "NativePoseFeedback",
    "NativePoseFeedbackCheckpoint",
    "POSE_HISTORY_CAPACITY",
    "PHYSICAL_RUN_APPROVAL",
    "RESIDENT_PHYSICAL_RUN_APPROVAL",
    "ResidentPhysicalRuntimeConfig",
    "ResidentRuntimeReport",
    "SensorMeasurementReport",
    "run_finite_sensor_measurement",
    "run_native_hardware_bounded_physical_control",
    "run_native_hardware_resident_control",
]
