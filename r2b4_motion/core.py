"""Closed motion decision boundary, independent of world mapping and planners.

External owners close measurements and controller proposals before this call.
Only the final safety gate owns the injected motor writer. Historical PWM and
native estimation remain available for offline captures; production uses the
external estimator and Pico servo path.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

from .acquisition import acquire
from .actuator import WheelActuatorController, WheelActuatorStateCheckpoint, WheelPiConfig, WheelSpeedMap
from .admission import AdmissionConfig, AdmissionStateCheckpoint, InputAdmission
from .chassis import ChassisControlConfig, DifferentialDriveKinematics
from .constraints import OperationalConstraintLayer, OperationalConstraintsConfig, OperationalConstraintsStateCheckpoint
from .contracts import (CommandMode, LifecycleState, LOCAL_FRAME_ID, LocalizationRequirement,
    MissionIntent, MissionLifecycle, MotionValidity, NavigationPlan, NavigationStatus,
    QualityState, RobotEstimate, TickContext)
from .contracts.navigation import Nav2NavigationInput
from .engine import PipelineLayers, TickEngine, TickInputs, TickResult
from .mission import MissionConfig, MissionManager, MissionStateCheckpoint
from .motion_realization import MotionRealizationConfig, MotionRealizationStateCheckpoint, MotionRealizer
from .motion_selection import MotionSelectionConfig, MotionSelectionStateCheckpoint, MotionSelector
from .navigation import Nav2GuidanceState, accept_nav2_guidance
from .safety import FinalSafetyGate, FinalSafetyStateCheckpoint, LidarSafetyConfig
from .servo import WheelServoConfig, WheelServoController, WheelServoStateCheckpoint
from .state_acceptance import NativeStateEstimator, NativeStateEstimatorConfig, NativeEstimatorStateCheckpoint


@dataclass(frozen=True, slots=True)
class CoreConfig:
    admission: AdmissionConfig
    estimation: NativeStateEstimatorConfig
    mission: MissionConfig
    motion_selection: MotionSelectionConfig
    motion_realization: MotionRealizationConfig
    operational_constraints: OperationalConstraintsConfig
    chassis_control: ChassisControlConfig
    servo_control: WheelServoConfig | None
    lidar_safety: LidarSafetyConfig | None
    critical_device_ids: frozenset[str] | None
    max_navigation_age_ns: int
    speed_map: WheelSpeedMap | None = None
    wheel_pi: WheelPiConfig | None = None

    def __post_init__(self):
        for name, kind in (("admission", AdmissionConfig), ("estimation", NativeStateEstimatorConfig),
                ("mission", MissionConfig), ("motion_selection", MotionSelectionConfig),
                ("motion_realization", MotionRealizationConfig),
                ("operational_constraints", OperationalConstraintsConfig),
                ("chassis_control", ChassisControlConfig)):
            if not isinstance(getattr(self, name), kind):
                raise TypeError(f"{name} must be {kind.__name__}")
        if type(self.max_navigation_age_ns) is not int or self.max_navigation_age_ns <= 0:
            raise ValueError("navigation age must be explicit positive nanoseconds")
        limits = self.operational_constraints.wheel_limits
        if (limits != self.motion_realization.wheel_limits
                or limits.track_width_m != self.chassis_control.track_width_m
                or self.estimation.track_width_m != limits.track_width_m):
            raise ValueError("motion core must share calibrated wheel geometry")
        if self.servo_control is not None:
            if not isinstance(self.servo_control, WheelServoConfig) or self.servo_control.wheel_limits != limits:
                raise ValueError("servo must use the canonical wheel limits")
            if self.speed_map is not None or self.wheel_pi is not None:
                raise ValueError("Pico owns wheel regulation; host PWM configuration is exclusive")
        elif not isinstance(self.speed_map, WheelSpeedMap) or not isinstance(self.wheel_pi, WheelPiConfig):
            raise ValueError("offline PWM requires explicit calibration and controller configuration")


@dataclass(frozen=True, slots=True)
class CoreStateCheckpoint:
    engine_last_context: TickContext | None
    admission: AdmissionStateCheckpoint
    estimation: NativeEstimatorStateCheckpoint
    mission: MissionStateCheckpoint
    navigation: Nav2GuidanceState
    operational_constraints: OperationalConstraintsStateCheckpoint
    actuator_control: WheelActuatorStateCheckpoint | WheelServoStateCheckpoint
    final_safety: FinalSafetyStateCheckpoint
    motion_realization: MotionRealizationStateCheckpoint
    motion_selection: MotionSelectionStateCheckpoint


class GuidanceAdmission:
    """Admit external proposals or a canonical local teleoperation command."""

    def __init__(self, config: CoreConfig):
        self.config = config
        self.state = Nav2GuidanceState()

    @property
    def pending_navigation_request(self):
        return self.state.request

    def evaluate(self, mission: MissionIntent, estimate: RobotEstimate,
            event: Nav2NavigationInput | None) -> NavigationPlan:
        estimate = estimate.in_local_frame()
        if mission.mode is not CommandMode.TELEOP:
            plan, self.state = accept_nav2_guidance(mission, estimate, None, event, self.state,
                max_scan_age_ns=self.config.max_navigation_age_ns,
                max_odom_age_ns=self.config.max_navigation_age_ns,
                minimum_motion_horizon_ns=(0 if self.config.servo_control is None
                    else self.config.servo_control.minimum_lease_ns))
            return plan
        self.state = Nav2GuidanceState()
        quality = estimate.localization_quality
        reason = None
        target = mission.velocity_target
        if mission.context != estimate.context or estimate.frame_id != LOCAL_FRAME_ID:
            reason = "CONTEXT_MISMATCH"
        elif mission.lifecycle is not MissionLifecycle.ACTIVE or target is None:
            reason = mission.stop_reason or "COMMAND_INACTIVE"
        elif (quality.heading is QualityState.LOST or not quality.local_pose_continuous
                or quality.pose_discontinuity
                or (abs(target.v_mps) > 1e-12 and quality.local_translation is QualityState.LOST)):
            reason = "LOCALIZATION_HOLD"
        if reason is not None:
            return NavigationPlan(mission.context, mission.mission_id, (), None,
                mission.constraints, 0., 0., NavigationStatus.IDLE, reason)
        validity = MotionValidity(mission.context,
            mission.context.monotonic_ns + self.config.motion_realization.max_control_gap_ns,
            LOCAL_FRAME_ID, f"TELEOP:{mission.mission_id}:odom{quality.generation}",
            LocalizationRequirement(abs(target.v_mps) > 1e-12, True, False))
        return NavigationPlan(mission.context, mission.mission_id, (), target,
            mission.constraints, 0., 0., NavigationStatus.ACTIVE, motion_validity=validity)


class MotionCore:
    """One deterministic decision and one final safety write per closed input."""

    def __init__(self, motor_writer, config: CoreConfig, *, navigation_backend=None):
        if not isinstance(config, CoreConfig):
            raise TypeError("config must be CoreConfig")
        self.config = config
        self._navigation_backend = navigation_backend
        self._admission = InputAdmission(config.admission)
        self._estimator = NativeStateEstimator(config.estimation)
        self._mission = MissionManager(config.mission)
        self._navigation = GuidanceAdmission(config)
        self._motion_selection = MotionSelector(config.motion_selection)
        self._motion_realization = MotionRealizer(config.motion_realization)
        self._operational_constraints = OperationalConstraintLayer(config.operational_constraints)
        self._actuator_control = (WheelServoController(config.servo_control) if config.servo_control is not None
            else WheelActuatorController(config.speed_map, config.wheel_pi))
        self._final_safety = FinalSafetyGate(motor_writer, config.lidar_safety,
            critical_device_ids=config.critical_device_ids, servo_targets=config.servo_control is not None)
        self._engine = TickEngine(PipelineLayers(acquire, self._admission, self._estimator,
            None, self._mission.evaluate, self._navigation.evaluate,
            self._motion_selection.evaluate, self._motion_realization.evaluate,
            self._operational_constraints.evaluate, DifferentialDriveKinematics(config.chassis_control),
            self._actuator_control, self._final_safety,
            navigation_with_nav2=self._navigation.evaluate))

    @property
    def tick_evidence(self):
        feedback = self._actuator_control.feedback_evidence
        return (self._estimator.last_update_evidence + self._engine.fault_evidence
            + (() if feedback is None or feedback.context != self._engine.checkpoint() else (feedback,)))

    def checkpoint(self) -> CoreStateCheckpoint:
        return CoreStateCheckpoint(self._engine.checkpoint(), self._admission.checkpoint(),
            self._estimator.checkpoint(), self._mission.checkpoint(), self._navigation.state,
            self._operational_constraints.checkpoint(), self._actuator_control.checkpoint(),
            self._final_safety.checkpoint(), self._motion_realization.checkpoint(),
            self._motion_selection.checkpoint())

    def restore(self, checkpoint: CoreStateCheckpoint):
        if not isinstance(checkpoint, CoreStateCheckpoint):
            raise TypeError("checkpoint must be CoreStateCheckpoint")
        if checkpoint.estimation.local_filter.last_context != checkpoint.engine_last_context:
            raise ValueError("estimator checkpoint must match decision context")
        for name in ("admission", "estimation", "mission", "operational_constraints", "actuator_control",
                "final_safety", "motion_realization", "motion_selection"):
            getattr(self, "_estimator" if name == "estimation" else "_"+name).restore(getattr(checkpoint, name))
        self._navigation.state = checkpoint.navigation
        self._engine.restore(checkpoint.engine_last_context)

    def close_inputs(self, inputs: TickInputs) -> TickInputs:
        if inputs.navigation_input is not None:
            return inputs
        backend = self._navigation_backend
        return replace(inputs, navigation_input=(Nav2NavigationInput(inputs.context) if backend is None
            else backend.poll(inputs.context)))

    def dispatch_pending_planner_request(self, monotonic_ns: int) -> bool:
        backend = self._navigation_backend
        if backend is not None:
            backend.submit(self._navigation.pending_navigation_request)
            return True
        return False

    def run_tick(self, inputs: TickInputs) -> TickResult:
        return self._engine.run_tick(inputs)

    def run_fault_tick(self, *args, **kwargs):
        return self._engine.run_fault_tick(*args, **kwargs)

    def set_timing_observer(self, observer):
        self._engine.set_timing_observer(observer)

    def close(self):
        backend, self._navigation_backend = self._navigation_backend, None
        if backend is not None:
            backend.close()
