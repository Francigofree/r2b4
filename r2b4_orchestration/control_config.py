"""Closed control/host composition values; never import runtime algorithms."""
from __future__ import annotations
from dataclasses import dataclass
import math
from r2b4_motion.admission import AdmissionConfig
from r2b4_motion.state_acceptance import NativeStateEstimatorConfig
from r2b4_motion.mission import MissionConfig
from r2b4_motion.motion_selection import MotionSelectionConfig
from r2b4_motion.motion_realization import MotionRealizationConfig
from r2b4_motion.constraints import OperationalConstraintsConfig
from r2b4_motion.chassis import ChassisControlConfig
from r2b4_motion.actuator import WheelSpeedMap, WheelPiConfig
from r2b4_motion.servo import WheelServoConfig
from r2b4_motion.safety import LidarSafetyConfig
from r2b4_hardware.gpio_motor import GpioMotorFrameSinkConfig
from r2b4_hardware.pico_config import PicoDriveConfig
from r2b4_hardware.sensor_config import NativeSensorHardwareConfig
from r2b4_hardware.counter_encoder import CounterEncoderBackendConfig
from r2b4_hardware.gpio_counter import GpioCounterPairConfig
from r2b4_orchestration.navigation_config import WorldModelConfig, NavigationConfig, AsyncL6PlannerConfig
from r2b4_orchestration.command_profiles import BoundedTeleopProfile, BoundedExploreProfile

def _finite_float(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not -float("inf") < value < float("inf")
    ):
        raise ValueError(f"{name} must be finite numeric")
    return float(value)


def _positive_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


@dataclass(frozen=True, slots=True)
class V3NavigationConfig:
    """Closed generic V3 local-perception and navigation configuration."""

    local_perception_min_range_m: float
    local_perception_max_range_m: float
    local_perception_max_points: int
    world_model: WorldModelConfig
    navigation: NavigationConfig
    async_l6: AsyncL6PlannerConfig

    def __post_init__(self) -> None:
        minimum_range = _finite_float(
            self.local_perception_min_range_m,
            "local_perception_min_range_m",
        )
        maximum_range = _finite_float(
            self.local_perception_max_range_m,
            "local_perception_max_range_m",
        )
        if minimum_range < 0.0 or maximum_range <= minimum_range:
            raise ValueError("local perception range must be finite and increasing")
        _positive_int(
            self.local_perception_max_points,
            "local_perception_max_points",
        )
        if not isinstance(self.world_model, WorldModelConfig):
            raise TypeError("world_model must be WorldModelConfig")
        if not isinstance(self.navigation, NavigationConfig):
            raise TypeError("navigation must be NavigationConfig")
        if not isinstance(self.async_l6, AsyncL6PlannerConfig):
            raise TypeError("async_l6 must be AsyncL6PlannerConfig")


@dataclass(frozen=True, slots=True)
class NativeControlCompositionConfig:
    """Immutable production control configuration with no edge authority."""

    speed_map: WheelSpeedMap
    admission: AdmissionConfig
    estimation: NativeStateEstimatorConfig
    world_model: WorldModelConfig
    mission: MissionConfig
    navigation: NavigationConfig
    async_l6: AsyncL6PlannerConfig
    motion_selection: MotionSelectionConfig
    motion_realization: MotionRealizationConfig
    operational_constraints: OperationalConstraintsConfig
    chassis_control: ChassisControlConfig
    wheel_pi: WheelPiConfig
    lidar_safety: LidarSafetyConfig | None
    critical_device_ids: frozenset[str] | None
    servo_control: WheelServoConfig | None = None

    def __post_init__(self) -> None:
        if self.servo_control is not None:
            if not isinstance(self.servo_control, WheelServoConfig):
                raise TypeError("servo_control must be WheelServoConfig or None")
            if self.servo_control.wheel_limits != self.operational_constraints.wheel_limits:
                raise ValueError("servo must share the canonical wheel limits")
        expected_types = (
            ("speed_map", self.speed_map, WheelSpeedMap),
            ("admission", self.admission, AdmissionConfig),
            ("estimation", self.estimation, NativeStateEstimatorConfig),
            ("world_model", self.world_model, WorldModelConfig),
            ("mission", self.mission, MissionConfig),
            ("navigation", self.navigation, NavigationConfig),
            ("async_l6", self.async_l6, AsyncL6PlannerConfig),
            ("motion_selection", self.motion_selection, MotionSelectionConfig),
            (
                "motion_realization",
                self.motion_realization,
                MotionRealizationConfig,
            ),
            (
                "operational_constraints",
                self.operational_constraints,
                OperationalConstraintsConfig,
            ),
            ("chassis_control", self.chassis_control, ChassisControlConfig),
            ("wheel_pi", self.wheel_pi, WheelPiConfig),
        )
        for name, value, expected_type in expected_types:
            if not isinstance(value, expected_type):
                raise TypeError(f"{name} must be {expected_type.__name__}")
        if self.estimation.track_width_m != self.chassis_control.track_width_m:
            raise ValueError("L3 and L10 must use the same injected track width")
        limits = self.navigation.wheel_limits
        if (limits != self.motion_realization.wheel_limits
                or limits != self.operational_constraints.wheel_limits
                or limits.track_width_m != self.chassis_control.track_width_m
                or limits.minimum_mps != self.speed_map.minimum_continuous_speed_mps
                or limits.minimum_mps != self.chassis_control.minimum_continuous_wheel_speed_mps
                or limits.maximum_mps != min(curve.points[-1].speed_mps for curve in self.speed_map.curves)):
            raise ValueError("motion layers must share calibrated wheel limits and geometry")
        if self.servo_control is None and (self.wheel_pi.minimum_reliable_speed_mps != self.estimation.minimum_reliable_wheel_speed_mps
                or self.wheel_pi.velocity_unreliable_below_mps != self.estimation.wheel_velocity_unreliable_below_mps):
            raise ValueError("L3 and L11 must share encoder velocity quality thresholds")
        # Historical capture configs predate the derived forward envelope.
        # Live resolution always supplies the existing L9/control-gap policy.
        if math.isfinite(self.navigation.operational_max_v_mps) and (
            self.navigation.operational_max_v_mps != self.operational_constraints.max_v_mps
            or self.navigation.operational_max_omega_rad_s != self.operational_constraints.max_omega_rad_s
            or self.navigation.operational_max_curvature_rad_per_m != self.operational_constraints.max_curvature_rad_per_m
            or self.navigation.motion_proof_horizon_ns < max(
                self.motion_realization.max_control_gap_ns,
                self.wheel_pi.max_control_gap_ns if self.servo_control is None else 0)
        ):
            raise ValueError("navigation must consume the derived operational motion envelope")
        if self.lidar_safety is not None and not isinstance(
            self.lidar_safety,
            LidarSafetyConfig,
        ):
            raise TypeError("lidar_safety must be LidarSafetyConfig or None")
        if self.critical_device_ids is not None:
            if not isinstance(self.critical_device_ids, frozenset):
                raise TypeError("critical_device_ids must be frozenset[str] or None")
            if not self.critical_device_ids:
                raise ValueError("critical_device_ids cannot be empty")
            if any(
                not isinstance(device_id, str) or not device_id.strip()
                for device_id in self.critical_device_ids
            ):
                raise ValueError("critical_device_ids must contain non-empty strings")


@dataclass(frozen=True, slots=True)
class ResidentLiveControlConfig:
    """Close the resident control layers and ACTIVE re-arm freshness bound."""

    control: NativeControlCompositionConfig
    max_preflight_age_ns: int = 250_000_000
    required_lidar_preflight_revisions: int = 3

    def __post_init__(self) -> None:
        if not isinstance(self.control, NativeControlCompositionConfig):
            raise TypeError("control must be NativeControlCompositionConfig")
        if (
            not isinstance(self.max_preflight_age_ns, int)
            or isinstance(self.max_preflight_age_ns, bool)
            or self.max_preflight_age_ns <= 0
        ):
            raise ValueError("max_preflight_age_ns must be a positive integer")
        if (
            not isinstance(self.required_lidar_preflight_revisions, int)
            or isinstance(self.required_lidar_preflight_revisions, bool)
            or not 1 <= self.required_lidar_preflight_revisions <= 32
        ):
            raise ValueError(
                "required_lidar_preflight_revisions must be within [1, 32]"
            )


@dataclass(frozen=True, slots=True)
class ResidentPhysicalControlConfig:
    """Immutable resident live-control and physical-output pair."""

    live_control: ResidentLiveControlConfig
    motor_output: GpioMotorFrameSinkConfig | PicoDriveConfig

    def __post_init__(self) -> None:
        if not isinstance(self.live_control, ResidentLiveControlConfig):
            raise TypeError("live_control must be ResidentLiveControlConfig")
        if not isinstance(self.motor_output, (GpioMotorFrameSinkConfig, PicoDriveConfig)):
            raise TypeError("motor_output must be GPIO or paired Pico configuration")
        if isinstance(self.motor_output,GpioMotorFrameSinkConfig) and self.live_control.control.servo_control is not None:
            raise ValueError("GPIO physical composition cannot use Pico servo control")
        if isinstance(self.motor_output,PicoDriveConfig) and (
                self.live_control.control.servo_control is None
                or not self.live_control.control.servo_control.require_mcu_feedback):
            raise ValueError('Pico physical composition requires MCU feedback and servo control')


@dataclass(frozen=True, slots=True)
class BoundedLiveControlConfig:
    """Close one finite command window and its preflight freshness bound."""

    command_profile: BoundedTeleopProfile | BoundedExploreProfile
    control: NativeControlCompositionConfig
    max_preflight_age_ns: int = 250_000_000

    def __post_init__(self) -> None:
        if not isinstance(
            self.command_profile,
            (BoundedTeleopProfile, BoundedExploreProfile),
        ):
            raise TypeError("command_profile must be a bounded command profile")
        if not isinstance(self.control, NativeControlCompositionConfig):
            raise TypeError("control must be NativeControlCompositionConfig")
        if self.command_profile.start_tick_id == 0:
            raise ValueError("command window must leave room for an earlier preflight tick")
        if (
            not isinstance(self.max_preflight_age_ns, int)
            or isinstance(self.max_preflight_age_ns, bool)
            or self.max_preflight_age_ns <= 0
        ):
            raise ValueError("max_preflight_age_ns must be a positive integer")


@dataclass(frozen=True, slots=True)
class BoundedPhysicalControlConfig:
    """Immutable live-control and physical-output configuration pair."""

    live_control: BoundedLiveControlConfig
    motor_output: GpioMotorFrameSinkConfig | PicoDriveConfig

    def __post_init__(self) -> None:
        if not isinstance(self.live_control, BoundedLiveControlConfig):
            raise TypeError("live_control must be BoundedLiveControlConfig")
        if not isinstance(self.motor_output,(GpioMotorFrameSinkConfig,PicoDriveConfig)):
            raise TypeError("motor_output must be GPIO or paired Pico configuration")
        if isinstance(self.motor_output,GpioMotorFrameSinkConfig) and self.live_control.control.servo_control is not None:
            raise ValueError("GPIO physical composition cannot use Pico servo control")
        if isinstance(self.motor_output,PicoDriveConfig) and (
                self.live_control.control.servo_control is None
                or not self.live_control.control.servo_control.require_mcu_feedback):
            raise ValueError('Pico physical composition requires MCU feedback and servo control')


@dataclass(frozen=True, slots=True)
class NativeEncoderRuntimeConfig:
    """Static counter ownership and wheel geometry, without sample policy."""

    counter_gpio: GpioCounterPairConfig
    left_step_distance_m: float
    right_step_distance_m: float

    def __post_init__(self) -> None:
        if not isinstance(self.counter_gpio, GpioCounterPairConfig):
            raise TypeError("counter_gpio must be GpioCounterPairConfig")
        for value, name in (
            (self.left_step_distance_m, "left_step_distance_m"),
            (self.right_step_distance_m, "right_step_distance_m"),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be finite and positive")

    def backend_config(
        self,
        *,
        maximum_sample_interval_ns: int,
        maximum_abs_velocity_mps: float,
        minimum_estimation_pulses: int = 4,
        minimum_estimation_window_ns: int = 40_000_000,
        maximum_estimation_window_ns: int = 250_000_000,
    ) -> CounterEncoderBackendConfig:
        """Add explicit V3 sample policy to the closed physical geometry."""

        return CounterEncoderBackendConfig(
            left_step_distance_m=self.left_step_distance_m,
            right_step_distance_m=self.right_step_distance_m,
            maximum_sample_interval_ns=maximum_sample_interval_ns,
            maximum_abs_velocity_mps=maximum_abs_velocity_mps,
            minimum_estimation_pulses=minimum_estimation_pulses,
            minimum_estimation_window_ns=minimum_estimation_window_ns,
            maximum_estimation_window_ns=maximum_estimation_window_ns,
        )


@dataclass(frozen=True, slots=True)
class BoundedPhysicalRuntimeConfig:
    """Immutable composition and schedule for one finite owner-loop run."""

    composition: BoundedPhysicalControlConfig
    tick_period_ns: int = 20_000_000
    encoder: NativeEncoderRuntimeConfig | None = None
    sensor_inputs: NativeSensorHardwareConfig | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.composition, BoundedPhysicalControlConfig):
            raise TypeError("composition must be BoundedPhysicalControlConfig")
        if (
            not isinstance(self.tick_period_ns, int)
            or isinstance(self.tick_period_ns, bool)
            or self.tick_period_ns <= 0
        ):
            raise ValueError("tick_period_ns must be a positive integer")
        if self.tick_period_ns > self.composition.live_control.max_preflight_age_ns:
            raise ValueError(
                "tick_period_ns cannot exceed the preflight freshness bound"
            )
        if self.encoder is not None and not isinstance(
            self.encoder,
            NativeEncoderRuntimeConfig,
        ):
            raise TypeError("encoder must be NativeEncoderRuntimeConfig or None")
        if self.sensor_inputs is not None and not isinstance(
            self.sensor_inputs,
            NativeSensorHardwareConfig,
        ):
            raise TypeError("sensor_inputs must be NativeSensorHardwareConfig or None")
        if self.sensor_inputs is not None:
            if self.encoder is None:
                raise ValueError("sensor_inputs require encoder runtime geometry")
            inputs = self.sensor_inputs.inputs
            if inputs.encoder_counter != self.encoder.counter_gpio:
                raise ValueError("sensor and runtime encoder GPIO configs must match")
            if (
                inputs.encoder_backend.left_step_distance_m
                != self.encoder.left_step_distance_m
                or inputs.encoder_backend.right_step_distance_m
                != self.encoder.right_step_distance_m
            ):
                raise ValueError("sensor and runtime encoder geometry must match")


@dataclass(frozen=True, slots=True)
class ResidentPhysicalRuntimeConfig:
    """Immutable resident composition, schedule and concrete sensor closure."""

    composition: ResidentPhysicalControlConfig
    sensor_inputs: NativeSensorHardwareConfig
    tick_period_ns: int = 20_000_000

    def __post_init__(self) -> None:
        if not isinstance(self.composition, ResidentPhysicalControlConfig):
            raise TypeError("composition must be ResidentPhysicalControlConfig")
        if not isinstance(self.sensor_inputs, NativeSensorHardwareConfig):
            raise TypeError("sensor_inputs must be NativeSensorHardwareConfig")
        if (
            not isinstance(self.tick_period_ns, int)
            or isinstance(self.tick_period_ns, bool)
            or self.tick_period_ns <= 0
        ):
            raise ValueError("tick_period_ns must be a positive integer")
        if self.tick_period_ns > self.composition.live_control.max_preflight_age_ns:
            raise ValueError(
                "tick_period_ns cannot exceed the preflight freshness bound"
            )

    @classmethod
    def from_bounded(
        cls,
        runtime: BoundedPhysicalRuntimeConfig,
        *,
        required_lidar_preflight_revisions: int = 3,
    ) -> ResidentPhysicalRuntimeConfig:
        """Reuse the canonical hardware/control config without its test profile."""

        if not isinstance(runtime, BoundedPhysicalRuntimeConfig):
            raise TypeError("runtime must be BoundedPhysicalRuntimeConfig")
        if runtime.sensor_inputs is None:
            raise ValueError("bounded runtime does not close native sensor inputs")
        bounded_live = runtime.composition.live_control
        return cls(
            composition=ResidentPhysicalControlConfig(
                live_control=ResidentLiveControlConfig(
                    control=bounded_live.control,
                    max_preflight_age_ns=bounded_live.max_preflight_age_ns,
                    required_lidar_preflight_revisions=(
                        required_lidar_preflight_revisions
                    ),
                ),
                motor_output=runtime.composition.motor_output,
            ),
            sensor_inputs=runtime.sensor_inputs,
            tick_period_ns=runtime.tick_period_ns,
        )



def core_config_from_native(config):
    """Resolve the actual motion boundary without world/planner configuration."""
    from r2b4_motion.core import CoreConfig
    return CoreConfig(config.admission, config.estimation, config.mission,
        config.motion_selection, config.motion_realization,
        config.operational_constraints, config.chassis_control,
        config.servo_control, config.lidar_safety, config.critical_device_ids,
        config.navigation.max_world_freshness_ns,
        config.speed_map if config.servo_control is None else None,
        config.wheel_pi if config.servo_control is None else None)

