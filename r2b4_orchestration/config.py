"""The sole production robot config resolver.

Files are read once, before hardware startup. Every configurable typed field is
required, including fields whose constructors support isolated unit fixtures.
No component receives paths or permission to reopen these documents.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, is_dataclass, replace
from enum import Enum
import hashlib
import json
import math
from pathlib import Path
import types
from typing import Union, get_args, get_origin, get_type_hints

from r2b4_perception.vision_config import vision_config_from_mapping
from r2b4_hardware.gpio_motor import GpioMotorFrameSinkConfig
from r2b4_hardware.multirate_inputs import MultiRateInputConfig
from r2b4_hardware.native_lidar_port import NativeLidarPortConfig
from r2b4_orchestration.navigation_config import Nav2PlannerConfig
from r2b4_orchestration.navigation_config import Nav2NavigationConfig
from r2b4_orchestration.navigation_config import PlannerRecoveryPolicy
from r2b4_hardware.rplidar_c1 import RplidarC1Config
from r2b4_orchestration.value_encoding import encode_value
from r2b4_orchestration.control_config import NativeControlCompositionConfig, V3NavigationConfig
from r2b4_orchestration.control_config import ResidentLiveControlConfig
from r2b4_orchestration.control_config import ResidentPhysicalControlConfig
from r2b4_orchestration.runtime_config import CommandIngressPolicy, EncoderProcessConfig, FollowPersonConfig, ImuProcessConfig, LidarProcessConfig, PlannerProcessConfig, RoomCruiseConfig
from r2b4_motion.contracts import ExplorePreferences, LidarCoveragePolicy
from r2b4_motion.device_health_policy import PRODUCTION_CRITICAL_DEVICE_IDS
from r2b4_motion.chassis import ChassisControlConfig
from r2b4_motion.actuator import WheelSpeedMap
from r2b4_hardware.lidar_config import LidarMatcherConfig
from r2b4_motion.wheel_motion import WheelMotionLimits
from r2b4_orchestration.runtime_performance import RuntimeAffinityConfig
from r2b4_hardware.configuration import NativeSensorPolicyConfig, POSE_FRAME_ID, _encoder_runtime_config, _motor_channel, _sensor_hardware_config
from r2b4_hardware.latest_lidar import SLAM_CONTRACT_ID, SLAM_CONFIDENCE_MODEL, SLAM_TRANSPORT
from r2b4_orchestration.control_config import ResidentPhysicalRuntimeConfig
from r2b4_hardware.pico_config import PicoDriveConfig
from r2b4_hardware.pico_drive_config import PicoTiming
from r2b4_motion.servo import WheelServoConfig


def _keys(value: object, expected: set[str], path: str) -> dict:
    if not isinstance(value, dict):
        raise ValueError(f"{path} must be an object")
    missing, unknown = expected - value.keys(), value.keys() - expected
    if missing or unknown:
        raise ValueError(f"{path}: missing={sorted(missing)}, unknown={sorted(unknown)}")
    return value


def _typed(kind, value, path: str):
    """Strict schema conversion: never consult dataclass defaults or coerce bools."""
    origin, args = get_origin(kind), get_args(kind)
    if origin in (Union, types.UnionType):
        if value is None and type(None) in args:
            return None
        for option in args:
            if option is type(None):
                continue
            try:
                return _typed(option, value, path)
            except (ValueError, TypeError):
                pass
        raise ValueError(f"{path}: invalid value for {kind}")
    if origin in (tuple, frozenset):
        if not isinstance(value, (list, tuple)):
            raise ValueError(f"{path} must be an array")
        if origin is tuple and len(args) > 1 and args[-1] is not Ellipsis:
            if len(args) != len(value):
                raise ValueError(f"{path}: invalid tuple length")
            return tuple(_typed(t, v, f"{path}[{i}]") for i, (t, v) in enumerate(zip(args, value)))
        values = (_typed(args[0], v, f"{path}[{i}]") for i, v in enumerate(value))
        return tuple(values) if origin is tuple else frozenset(values)
    if isinstance(kind, type) and is_dataclass(kind):
        names = {f.name for f in fields(kind) if f.init}
        _keys(value, names, path)
        hints = get_type_hints(kind)
        return kind(**{key: _typed(hints[key], value[key], f"{path}.{key}") for key in names})
    if isinstance(kind, type) and issubclass(kind, Enum):
        return kind(value)
    if kind is float:
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{path} must be finite numeric")
        return float(value)
    if kind in (str, int, bool):
        if type(value) is not kind:
            raise ValueError(f"{path} must be {kind.__name__}")
        return value
    raise TypeError(f"Unsupported config type at {path}: {kind}")


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate config key: {key}")
        result[key] = value
    return result


def _read(path: Path) -> dict:
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"{path}: expected regular non-symlink config file")
    try:
        value = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique_object,
                           parse_constant=lambda value: (_ for _ in ()).throw(ValueError(f"nonfinite JSON: {value}")))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"{path}: invalid UTF-8 JSON") from exc
    if not isinstance(value, dict):
        raise ValueError(f"{path}: expected JSON object")
    return value


def _validate_temporal_invariants(*, tick_ns, control, sensor_policy, lidar) -> None:
    """Fail before hardware opens when temporal authorities conflict."""
    if tick_ns > min(
        control.admission.max_sample_age_ns,
        control.estimation.max_dt_ns,
        control.wheel_pi.max_control_gap_ns,
        control.motion_realization.max_control_gap_ns,
    ):
        raise ValueError("control period exceeds freshness/control gap")
    if control.async_l6.request_timeout_ns >= control.async_l6.transport_timeout_ns:
        raise ValueError("planner deadline exceeds transport watchdog")
    if lidar.maximum_result_age_ns != sensor_policy.lidar_maximum_result_age_ns:
        raise ValueError("LiDAR transport/source freshness limits conflict")
    if (
        sensor_policy.encoder_maximum_estimation_window_ns
        > control.wheel_pi.max_feedback_uncertainty_ns
    ):
        raise ValueError(
            "encoder estimation window exceeds actuator feedback uncertainty budget"
        )
    if control.wheel_pi.max_feedback_age_ns > control.admission.max_sample_age_ns:
        raise ValueError("actuator feedback age exceeds admission freshness")
    if (
        control.navigation.max_world_freshness_ns
        != control.motion_realization.max_world_freshness_ns
    ):
        raise ValueError("navigation/motion world freshness mismatch")


@dataclass(frozen=True, slots=True)
class RuntimeEdgeConfig:
    command_ingress: CommandIngressPolicy
    multirate: MultiRateInputConfig
    planner_recovery: PlannerRecoveryPolicy
    encoder_process: EncoderProcessConfig
    imu_process: ImuProcessConfig
    lidar_process: LidarProcessConfig
    planner_process: PlannerProcessConfig
    pose_history_capacity: int
    nav2_planner: Nav2PlannerConfig | None = None
    nav2_navigation: Nav2NavigationConfig | None = None

    def __post_init__(self):
        if type(self.pose_history_capacity) is not int or self.pose_history_capacity <= 0:
            raise ValueError("pose_history_capacity must be a positive integer")
        if self.nav2_planner is not None and not isinstance(self.nav2_planner, Nav2PlannerConfig):
            raise TypeError("nav2_planner must be Nav2PlannerConfig or None")
        if self.nav2_navigation is not None and not isinstance(self.nav2_navigation, Nav2NavigationConfig):
            raise TypeError("nav2_navigation must be Nav2NavigationConfig or None")
        if self.nav2_planner is not None and self.nav2_navigation is not None:
            raise ValueError("Nav2 planner-only and controller edges are exclusive")


@dataclass(frozen=True, slots=True)
class ResolvedRobotConfig:
    """One immutable effective snapshot shared by live, capture and replay."""
    runtime: ResidentPhysicalRuntimeConfig
    lidar: NativeLidarPortConfig
    affinity: RuntimeAffinityConfig
    edges: RuntimeEdgeConfig
    # None is reserved for historical typed snapshots. Live resolution requires
    # the host behavior profile explicitly, never constructor defaults.
    roomcruise: RoomCruiseConfig | None = None
    followperson: FollowPersonConfig | None = None

    def __post_init__(self) -> None:
        control = self.runtime.composition.live_control.control
        sensors = self.runtime.sensor_inputs
        nav2 = self.edges.nav2_planner
        if control.navigation.full_nav2_enabled != (self.edges.nav2_navigation is not None):
            raise ValueError("full navigation policy must match the resolved Nav2 edge")
        if control.navigation.full_nav2_enabled and self.lidar.global_backend != "slam_toolbox":
            raise ValueError("Nav2 controller requires the SLAM Toolbox map source")
        if control.navigation.global_planner_enabled != (nav2 is not None):
            raise ValueError("global planner policy must match the resolved Nav2 edge")
        if nav2 is not None:
            if not control.async_l6.enabled or not control.async_l6.completion_inputs:
                raise ValueError("Nav2 requires the isolated async planner completion path")
            if nav2.request_timeout_s * 1e9 >= control.async_l6.request_timeout_ns:
                raise ValueError("Nav2 deadline must leave time for the V3 local rollout")
            if self.lidar.global_backend != "slam_toolbox":
                raise ValueError("Nav2 requires the current SLAM Toolbox map source")
        if self.roomcruise is not None:
            if any(getattr(control.navigation, field.key) != field.value for field in self.roomcruise.preferences.as_fields()):
                raise ValueError("navigation fallback preferences differ from the resolved RoomCruise profile")
            if (self.roomcruise.max_v_mps > self.edges.command_ingress.maximum_linear_speed_mps
                    or self.roomcruise.max_omega_rad_s > self.edges.command_ingress.maximum_angular_speed_rad_s):
                raise ValueError("RoomCruise envelope exceeds command ingress acceptance limits")
        if self.followperson is not None and (
            self.followperson.max_v_mps > self.edges.command_ingress.maximum_linear_speed_mps
            or self.followperson.max_omega_rad_s > self.edges.command_ingress.maximum_angular_speed_rad_s
        ):
            raise ValueError("FollowPerson envelope exceeds command ingress acceptance limits")
        if control.lidar_safety is None or control.critical_device_ids != PRODUCTION_CRITICAL_DEVICE_IDS:
            raise ValueError("resolved production config requires canonical safety inputs")
        if control.world_model.local_costmap_max_points_per_scan != sensors.inputs.lidar_source.local_perception_max_points:
            raise ValueError("world-model and LiDAR point budget mismatch")
        encoder = sensors.inputs.encoder_source
        if (encoder.minimum_reliable_speed_mps != control.estimation.minimum_reliable_wheel_speed_mps
                or encoder.velocity_unreliable_below_mps != control.estimation.wheel_velocity_unreliable_below_mps):
            raise ValueError("encoder source and control velocity quality thresholds mismatch")
        if control.lidar_safety.minimum_clearance_m != sensors.lidar_danger_zone_m or self.lidar.danger_zone_m != sensors.lidar_danger_zone_m:
            raise ValueError("LiDAR safety clearance mismatch")
        body = control.navigation
        expected_bounds = (body.footprint_center_x_m - body.footprint_length_m/2,
                           body.footprint_center_x_m + body.footprint_length_m/2,
                           -body.footprint_width_m/2, body.footprint_width_m/2)
        if (control.lidar_safety.clearance_basis != "BODY_OUTLINE"
                or self.lidar.safety_body_bounds_m != expected_bounds):
            raise ValueError("LiDAR body clearance geometry mismatch")
        if control.lidar_safety.directional_policy != self.lidar.directional_policy:
            raise ValueError("LiDAR directional safety producer/consumer policy mismatch")
        if control.lidar_safety.maximum_sample_age_ns != sensors.inputs.lidar_source.maximum_measurement_age_ns:
            raise ValueError("LiDAR safety/source freshness mismatch")
        if self.lidar.maximum_result_age_ns != sensors.inputs.lidar_backend.maximum_result_age_ns:
            raise ValueError("LiDAR matcher/source freshness mismatch")
        if control.estimation.frame_id != sensors.inputs.lidar_source.pose_frame_id:
            raise ValueError("localization frame mismatch")
        if any(getattr(self.lidar.matcher, name) != getattr(sensors.inputs.lidar_source, name)
               for name in ("lidar_x_offset_m", "lidar_y_offset_m")):
            raise ValueError("LiDAR matcher/local geometry extrinsics mismatch")
        if (math.hypot(control.navigation.footprint_length_m / 2 + abs(control.navigation.footprint_center_x_m),
                       control.navigation.footprint_width_m / 2)
                + control.navigation.footprint_safety_margin_m >= control.world_model.local_costmap_radius_m):
            raise ValueError("robot footprint does not fit inside the local costmap")
        if self.edges.encoder_process.sample_period_ns > sensors.inputs.encoder_backend.maximum_sample_interval_ns:
            raise ValueError("encoder process period exceeds sample interval")
        if self.edges.imu_process.sample_period_ns > sensors.inputs.imu_backend.maximum_sample_age_ns:
            raise ValueError("IMU process period exceeds freshness")
        if self.edges.multirate.max_snapshot_age_ns > control.admission.max_sample_age_ns:
            raise ValueError("multirate snapshot freshness exceeds admission limit")
        ingress = self.edges.command_ingress
        if ingress.reader_poll_s * 1_000_000_000 >= ingress.maximum_ttl_ns:
            raise ValueError("command reader poll must be shorter than command TTL")
        multirate = self.edges.multirate
        source_limits = {
            "WHEEL_ENCODERS": sensors.inputs.encoder_backend.maximum_sample_interval_ns,
            "BNO055_IMU": sensors.inputs.imu_backend.maximum_sample_age_ns,
            "RPLIDAR_C1": control.lidar_safety.maximum_sample_age_ns,
        }
        for device_id in control.critical_device_ids:
            budget = min(multirate.max_snapshot_age_ns, control.admission.max_sample_age_ns,
                         source_limits[device_id])
            if multirate.period_for(device_id, critical=True) > budget:
                raise ValueError(f"multirate period exceeds freshness for {device_id}")
        if multirate.auxiliary_default_period_ns > multirate.max_snapshot_age_ns or any(
            item.period_ns > multirate.max_snapshot_age_ns for item in multirate.source_periods
        ):
            raise ValueError("multirate period exceeds snapshot freshness")

    @property
    def navigation(self) -> V3NavigationConfig:
        control = self.runtime.composition.live_control.control
        source = self.runtime.sensor_inputs.inputs.lidar_source
        return V3NavigationConfig(source.local_perception_min_range_m,
                                  source.local_perception_max_range_m,
                                  source.local_perception_max_points,
                                  control.world_model, control.navigation, control.async_l6)

    def as_dict(self) -> dict:
        return encode_value(self)

    def configuration_diagnostics(self) -> dict:
        """Passive startup/status evidence; never changes execution or tuning."""
        control = self.runtime.composition.live_control.control
        nav = control.navigation
        wheels = nav.wheel_limits
        knobs = []

        def note(priority, path, state, detail):
            knobs.append(dict(priority=priority, path=path, state=state, detail=detail))

        if nav.localization_recovery_omega_rad_s < wheels.minimum_center_spin_rad_s:
            note("P1", "layers.navigation.localization_recovery_omega_rad_s", "UNREALIZABLE",
                 "Captured recovery request is below the wheel floor; it remains HOLD during historical replay.")
        if nav.minimum_planning_speed_mps < wheels.target_floor_mps:
            note("P1", "layers.navigation.minimum_planning_speed_mps", "SHADOWED_RANGE",
                 "Values below the derived target wheel floor do not lower nonzero rollout samples.")
        note("P1", "speed_map.curves.*.startup_pwm", "METADATA_ONLY",
             "Validated calibration metadata; actuator realization uses calibrated speed curves, not startup_pwm.")
        note("P1", "layers.mission.default_constraints.corridor_radius_m", "METADATA_ONLY",
             "Carried as guidance metadata; it does not enforce a geometric corridor.")
        note("P2", "fizika.encoder_impulzus_per_fordulat", "METADATA_ONLY",
             "Distance estimation uses calibrated metres per pulse (lepes_hossz_m and side multipliers).")
        note("P2", "layers.navigation.follow_person_search_step_ns", "COMPATIBILITY_ONLY",
             "Historical configuration field; current bounded FOLLOW search uses angular segments.")
        for path in ("layers.motion_realization.cruise_v_mps", "layers.motion_realization.distance_gain"):
            note("P2", path, "WAYPOINT_ONLY",
                 "Used by waypoint realization; it does not tune EXPLORE trajectory speed.")
        if control.motion_realization.max_requested_omega_rad_s > control.mission.default_constraints.max_omega_rad_s:
            note("P1", "layers.motion_realization.max_requested_omega_rad_s", "SHADOWED_RANGE",
                 "Values above the mission angular cap cannot increase executable angular speed.")
        if control.async_l6.completion_inputs:
            for path in ("layers.async_l6.release_tick_gap", "layers.async_l6.release_delay_ns",
                         "layers.navigation.trajectory_replan_min_tick_gap"):
                note("P2", path, "INACTIVE_IN_PRODUCTION_MODE",
                     "Completion-input mode uses measured completion/monotonic time; retained for alternate paths and replay.")
        room = None
        if self.roomcruise is not None:
            mission_v = min(self.roomcruise.max_v_mps, control.mission.default_constraints.max_v_mps)
            mission_omega = min(self.roomcruise.max_omega_rad_s, control.mission.default_constraints.max_omega_rad_s)
            straight_cap = min(mission_v, control.operational_constraints.max_v_mps, wheels.maximum_mps)
            room = dict(requested_max_v_mps=self.roomcruise.max_v_mps,
                        requested_max_omega_rad_s=self.roomcruise.max_omega_rad_s,
                        mission_max_v_mps=mission_v, mission_max_omega_rad_s=mission_omega,
                        steady_straight_max_v_mps=straight_cap if straight_cap >= wheels.minimum_mps else 0.0,
                        centered_spin_available=min(mission_omega, control.operational_constraints.max_omega_rad_s,
                                                    control.motion_realization.max_requested_omega_rad_s)
                            >= wheels.minimum_center_spin_rad_s)
        follow = None
        if self.followperson is not None:
            mission_v = min(self.followperson.max_v_mps, control.mission.default_constraints.max_v_mps)
            mission_omega = min(self.followperson.max_omega_rad_s, control.mission.default_constraints.max_omega_rad_s)
            straight_cap = min(mission_v, control.operational_constraints.max_v_mps, wheels.maximum_mps)
            spin_cap = min(mission_omega, control.operational_constraints.max_omega_rad_s,
                           control.motion_realization.max_requested_omega_rad_s)
            follow = dict(requested_max_v_mps=self.followperson.max_v_mps,
                          requested_max_omega_rad_s=self.followperson.max_omega_rad_s,
                          mission_max_v_mps=mission_v, mission_max_omega_rad_s=mission_omega,
                          steady_straight_max_v_mps=straight_cap if straight_cap >= wheels.minimum_mps else 0.0,
                          centered_spin_available=spin_cap >= wheels.minimum_center_spin_rad_s)
            if not follow["centered_spin_available"]:
                note("P1", "behavior.followperson.max_omega_rad_s", "PARTIAL_CAPABILITY",
                     "The effective FOLLOW angular cap is below the calibrated centered-spin floor; pivot and search cannot turn in place.")
        if nav.follow_person_minimum_follow_speed_mps < max(wheels.target_floor_mps, nav.minimum_planning_speed_mps):
            note("P2", "layers.navigation.follow_person_minimum_follow_speed_mps", "SHADOWED_RANGE",
                 "The heading slowdown floor does not lower the calibrated/planner nonzero rollout minimum; distance braking can still request a smaller cap and HOLD.")
        return dict(minimum_center_spin_rad_s=wheels.minimum_center_spin_rad_s,
                    target_center_spin_rad_s=wheels.target_center_spin_rad_s,
                    minimum_continuous_wheel_speed_mps=wheels.minimum_mps,
                    minimum_target_wheel_speed_mps=wheels.target_floor_mps,
                    minimum_planning_speed_mps=nav.minimum_planning_speed_mps,
                    localization_recovery_omega_rad_s=nav.localization_recovery_omega_rad_s,
                    roomcruise=room, followperson=follow, knobs=knobs)

    @property
    def snapshot_id(self) -> str:
        return hashlib.sha256(json.dumps(self.as_dict(), sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()

    def bounded(self, command_profile):
        from r2b4_orchestration.control_config import BoundedLiveControlConfig
        from r2b4_orchestration.control_config import BoundedPhysicalControlConfig
        from r2b4_orchestration.control_config import BoundedPhysicalRuntimeConfig, NativeEncoderRuntimeConfig
        live = self.runtime.composition.live_control
        sensors = self.runtime.sensor_inputs
        backend = sensors.inputs.encoder_backend
        return BoundedPhysicalRuntimeConfig(
            composition=BoundedPhysicalControlConfig(
                live_control=BoundedLiveControlConfig(command_profile, live.control, live.max_preflight_age_ns),
                motor_output=self.runtime.composition.motor_output),
            tick_period_ns=self.runtime.tick_period_ns,
            encoder=NativeEncoderRuntimeConfig(sensors.inputs.encoder_counter, backend.left_step_distance_m, backend.right_step_distance_m),
            sensor_inputs=sensors)


class ConfigResolver:
    """Single-use resolver; failing validation occurs before any device opens."""
    def __init__(self, hardware_path: str | Path, physics_path: str | Path,
                 speed_map_path: str | Path, control_path: str | Path):
        self._paths = tuple(Path(p) for p in (hardware_path, physics_path, speed_map_path, control_path))
        self._resolved = None

    @classmethod
    def for_project(cls, root: str | Path) -> ConfigResolver:
        conf = Path(root) / "conf"
        return cls(*(conf / name for name in ("hardver.json", "fizika.json", "speed_map.json", "vezerles.json")))

    def resolve(self) -> ResolvedRobotConfig:
        if self._resolved is None:
            self._resolved = self.from_documents(*(_read(path) for path in self._paths))
        return self._resolved

    @staticmethod
    def from_documents(hardware: dict, physics: dict, speed_map: dict, control: dict) -> ResolvedRobotConfig:
        h, p, c = hardware, physics, control
        _keys(h, {"motorok", "encoderek", "lidar", "imu", "gpio_chip", "camera", "person_detection"} | ({"drive"} if "drive" in h else set()), "hardver")
        _keys(h["motorok"], {"bal_oldal", "jobb_oldal"}, "hardver.motorok")
        for side in ("bal_oldal", "jobb_oldal"):
            _keys(h["motorok"][side], {"gpio_in1", "gpio_in2", "invert"}, f"hardver.motorok.{side}")
        _keys(h["encoderek"], {"bal_a_pin", "bal_b_pin", "jobb_a_pin", "jobb_b_pin", "count_mode", "input_pull_up", "invert_bal", "invert_jobb"}, "hardver.encoderek")
        _keys(h["lidar"], {"port", "baudrate"}, "hardver.lidar")
        _keys(h["imu"], {"provider", "bno055"}, "hardver.imu")
        _keys(h["imu"]["bno055"], {"bus", "address", "use_external_crystal"}, "hardver.imu.bno055")
        calibration_names = {"imu_heading_clockwise_positive", "imu_yaw_rate_axis", "imu_yaw_rate_clockwise_positive", "imu_yaw_offset_rad"}
        _keys(p, {"nyomtav_szelesseg_m", "encoder_impulzus_per_fordulat", "lepes_hossz_m", "lepes_hossz_bal_szorzo", "lepes_hossz_jobb_szorzo", "footprint_length_m", "footprint_width_m", "footprint_center_x_m", "lidar_x_offset_m", "lidar_y_offset_m", "encoder_forward_b_level", "imu_axis_order", "imu_axis_sign"} | calibration_names | ({"lidar_z_offset_m"} if "lidar_z_offset_m" in p else set()), "fizika")
        _keys(c, {"behavior", "layers", "local_perception", "sensor_policy", "motor", "encoder", "imu", "lidar_driver", "lidar_pose", "lidar_runtime", "runtime_affinity", "runtime"} | ({"drive"} if "drive" in c else set()), "vezerles")
        if ("drive" in h) != ("drive" in c):
            raise ValueError('Pico hardware and drive policy must be selected together')
        _keys(c["behavior"], {"roomcruise", "followperson"}, "behavior")
        roomcruise = _typed(RoomCruiseConfig, c["behavior"]["roomcruise"], "behavior.roomcruise")
        followperson = _typed(FollowPersonConfig, c["behavior"]["followperson"], "behavior.followperson")
        runtime = {"nav2_navigation": None, **c["runtime"]}
        edge_names = {f.name for f in fields(RuntimeEdgeConfig)}
        _keys(runtime, edge_names | {"tick_period_ns", "max_preflight_age_ns", "required_lidar_preflight_revisions"}, "runtime")
        edges = _typed(RuntimeEdgeConfig, {k: runtime[k] for k in edge_names}, "runtime")
        _keys(c["sensor_policy"], {f.name for f in fields(NativeSensorPolicyConfig)} - calibration_names, "sensor_policy")
        policy = _typed(NativeSensorPolicyConfig, {**c["sensor_policy"], **{k:p[k] for k in calibration_names}}, "sensor_policy")
        local = _keys(c["local_perception"], {"min_range_m", "max_range_m", "max_points"}, "local_perception")
        layers = dict(c["layers"])
        layers["estimation"] = {"maximum_wheel_imu_skew_ns": 0, "local_provider": "native",
                                "global_provider": "native", **layers["estimation"]}
        for section, derived_names in {
            "estimation": {"frame_id", "track_width_m", "minimum_reliable_wheel_speed_mps", "wheel_velocity_unreliable_below_mps", "global_pose_max_age_ns", "initial_map_pose"},
            "wheel_pi": {"minimum_reliable_speed_mps", "velocity_unreliable_below_mps"},
            "navigation": {"footprint_length_m", "footprint_width_m", "footprint_center_x_m", "wheel_limits", "localization_recovery_omega_rad_s", "global_planner_enabled", "full_nav2_enabled",
                           "operational_max_v_mps", "operational_max_omega_rad_s",
                           "operational_max_curvature_rad_per_m", "motion_proof_horizon_ns"} | ExplorePreferences.field_names(),
            "motion_realization": {"wheel_limits", "max_world_freshness_ns"},
            "operational_constraints": {"wheel_limits", "degraded_velocity_scale", "degraded_acceleration_scale"},
            "world_model": {
                "local_costmap_max_points_per_scan",
                "person_camera_horizontal_fov_rad",
                "person_camera_yaw_offset_rad",
            },
            "lidar_safety": {"device_id", "maximum_sample_age_ns", "clearance_basis", "directional_policy"},
        }.items():
            layer_type = get_type_hints(NativeControlCompositionConfig)[section]
            if get_origin(layer_type) in (Union, types.UnionType):
                layer_type = next(t for t in get_args(layer_type) if is_dataclass(t))
            _keys(layers[section], {f.name for f in fields(layer_type)} - derived_names, f"layers.{section}")

        vision = vision_config_from_mapping(h,
            maximum_frame_age_ns=policy.camera_maximum_frame_age_ns)
        camera_geometry = vision.camera_geometry
        world_tracking_enabled = layers["world_model"].get("person_tracking_enabled")
        if type(world_tracking_enabled) is not bool:
            raise ValueError("layers.world_model.person_tracking_enabled must be bool")
        if world_tracking_enabled and camera_geometry is None:
            raise ValueError("person tracking requires enabled camera geometry")

        resolved_speed_map = WheelSpeedMap.from_mapping(speed_map)
        minimum_speed = resolved_speed_map.minimum_continuous_speed_mps
        wheel_limits = dict(track_width_m=p["nyomtav_szelesseg_m"], minimum_mps=minimum_speed,
                            maximum_mps=min(curve.points[-1].speed_mps for curve in resolved_speed_map.curves),
                            target_minimum_mps=layers["operational_constraints"]["minimum_target_wheel_speed_mps"])
        recovery_omega = _typed(WheelMotionLimits, wheel_limits, "wheel_limits").target_center_spin_rad_s
        if recovery_omega == 0.0:
            # Recovery is an intentional turn reference, not a minimum wheel
            # speed. Use the existing degraded angular envelope when the
            # operational wheel deadband is disabled.
            recovery_omega = min(
                layers["operational_constraints"]["max_omega_rad_s"],
                layers["mission"]["default_constraints"]["max_omega_rad_s"],
                layers["motion_realization"]["max_requested_omega_rad_s"],
            ) * layers["navigation"]["localization_degraded_speed_scale"]
        layers["estimation"] = {**layers["estimation"], "track_width_m":p["nyomtav_szelesseg_m"], "frame_id":POSE_FRAME_ID,
                                "initial_map_pose": None,
                                "global_pose_max_age_ns": layers["admission"]["global_pose_max_age_ns"],
                                "minimum_reliable_wheel_speed_mps":policy.encoder_minimum_reliable_speed_mps,
                                "wheel_velocity_unreliable_below_mps":policy.encoder_velocity_unreliable_below_mps}
        layers["wheel_pi"] = {**layers["wheel_pi"],
                              "minimum_reliable_speed_mps":policy.encoder_minimum_reliable_speed_mps,
                              "velocity_unreliable_below_mps":policy.encoder_velocity_unreliable_below_mps}
        layers["navigation"] = {**layers["navigation"], "footprint_length_m":p["footprint_length_m"], "footprint_width_m":p["footprint_width_m"],
                                "footprint_center_x_m": p["footprint_center_x_m"],
                                "localization_recovery_omega_rad_s": recovery_omega,
                                "operational_max_v_mps": layers["operational_constraints"]["max_v_mps"],
                                "operational_max_omega_rad_s": layers["operational_constraints"]["max_omega_rad_s"],
                                "operational_max_curvature_rad_per_m": layers["operational_constraints"]["max_curvature_rad_per_m"],
                                "global_planner_enabled": edges.nav2_planner is not None,
                                "full_nav2_enabled": edges.nav2_navigation is not None,
                                "motion_proof_horizon_ns": max(layers["motion_realization"]["max_control_gap_ns"],
                                                               layers["wheel_pi"]["max_control_gap_ns"]),
                                **{field.key: field.value for field in roomcruise.preferences.as_fields()}}
        layers["motion_realization"] = {**layers["motion_realization"],
                                       "max_world_freshness_ns": layers["navigation"]["max_world_freshness_ns"]}
        for section in ("navigation", "motion_realization", "operational_constraints"):
            layers[section] = {**layers[section], "wheel_limits":wheel_limits}
        # Compatibility fields for old captured configs, absent from the live
        # tuning surface. Localization does not own another L9 speed envelope.
        layers["operational_constraints"] = {
            "degraded_velocity_scale": 1.0, "degraded_acceleration_scale": 1.0,
            **layers["operational_constraints"]}
        layers["world_model"] = {
            **layers["world_model"],
            "local_costmap_max_points_per_scan": local["max_points"],
            # Compatibility-only fallback for historical observations/captures.
            # New live person detections carry frame-specific projected bearings.
            "person_camera_horizontal_fov_rad": (
                None
                if camera_geometry is None
                else math.radians(camera_geometry.factory.horizontal_fov_deg)
            ),
            "person_camera_yaw_offset_rad": (
                None
                if camera_geometry is None
                else math.radians(camera_geometry.mount.yaw_deg)
            ),
        }
        layers["lidar_safety"] = {**layers["lidar_safety"], "device_id":"RPLIDAR_C1", "maximum_sample_age_ns":policy.lidar_maximum_measurement_age_ns,
                                  "clearance_basis": "BODY_OUTLINE",
                                  "directional_policy": (asdict(LidarCoveragePolicy())
                                      if c["lidar_driver"].get("provider") == "slamtec_sdk" else None)}
        # Servo output is an explicit offline composition option until the
        # paired Pico input/output provider and lifecycle are wired. A layer
        # setting alone must not switch physical owners.
        derived = {"speed_map", "chassis_control", "critical_device_ids", "servo_control"}
        hints = get_type_hints(NativeControlCompositionConfig)
        _keys(layers, {f.name for f in fields(NativeControlCompositionConfig)} - derived, "layers")
        typed_layers = {name: _typed(hints[name], value, f"layers.{name}") for name, value in layers.items()}
        resolved_control = NativeControlCompositionConfig(**typed_layers,
            speed_map=resolved_speed_map,
            chassis_control=ChassisControlConfig(
                _typed(float,p["nyomtav_szelesseg_m"],"track_width_m"),
                resolved_speed_map.minimum_continuous_speed_mps,
            ),
            critical_device_ids=PRODUCTION_CRITICAL_DEVICE_IDS)
        if (
            resolved_control.motion_selection.reversal_min_omega_rad_s
            > resolved_control.operational_constraints.max_omega_rad_s
        ):
            raise ValueError("motion-selection reversal threshold exceeds operational omega limit")
        navigation = V3NavigationConfig(_typed(float,local["min_range_m"],"local.min_range_m"),
            _typed(float,local["max_range_m"],"local.max_range_m"),_typed(int,local["max_points"],"local.max_points"),
            resolved_control.world_model, resolved_control.navigation, resolved_control.async_l6)
        motor = _keys({"pwm_backend": "lgpio", **c["motor"]},
                      {"pwm_frequency_hz", "pwm_decay_mode", "pwm_backend"}, "motor")
        _keys(c["encoder"], {"edge_history_capacity", "diagnostic_event_capacity"}, "encoder")
        imu_policy = _keys({"maximum_sample_latency_ns": None, **c["imu"]},
            {"operation_mode", "startup_timeout_ns", "startup_poll_interval_ns", "maximum_sample_latency_ns"}, "imu")
        encoder = _encoder_runtime_config(h, p, gpio_chip=h["gpio_chip"], policy=c["encoder"])
        if "drive" in h:
            hardware_drive = _keys(h["drive"], {"provider", "port", "board_id_hex"}, "hardver.drive")
            drive_policy = _keys(c["drive"], {"provider", "timing", "config_revision", "maximum_feedback_age_ns", "ready_timeout_s", "stop_timeout_s", "poll_interval_s"}, "drive")
            if hardware_drive['provider'] != 'pico2w' or drive_policy['provider'] != 'pico2w' or motor['pwm_backend'] != 'pico2w':
                raise ValueError('Pico encoder/motor providers and PWM backend must be selected together')
            motor_output = PicoDriveConfig(hardware_drive['port'], hardware_drive['board_id_hex'],
                encoder.counter_gpio.pins,
                _motor_channel(h['motorok'],'bal_oldal',motor['pwm_decay_mode']),
                _motor_channel(h['motorok'],'jobb_oldal',motor['pwm_decay_mode']),
                motor['pwm_frequency_hz'], _typed(PicoTiming,drive_policy['timing'],'drive.timing'),
                *(_typed(kind,drive_policy[name],f'drive.{name}') for name,kind in
                  (('config_revision',int),('maximum_feedback_age_ns',int),('ready_timeout_s',float),('stop_timeout_s',float),('poll_interval_s',float))))
            from r2b4_hardware.pico_drive import CLOCK_MAXIMUM_UNCERTAINTY_NS, DEADLINE_REACTION_GUARD_US
            resolved_control = replace(resolved_control, servo_control=WheelServoConfig(
                resolved_control.operational_constraints.wheel_limits,
                motor_output.timing.maximum_lease_us*1000, require_mcu_feedback=True,
                maximum_feedback_age_ns=motor_output.maximum_feedback_age_ns,
                minimum_lease_ns=_typed(int, runtime['tick_period_ns'], 'runtime.tick_period_ns')
                    + CLOCK_MAXIMUM_UNCERTAINTY_NS + DEADLINE_REACTION_GUARD_US*1000))
        else:
            motor_output = GpioMotorFrameSinkConfig(_motor_channel(h["motorok"],"bal_oldal",motor["pwm_decay_mode"]),
                _motor_channel(h["motorok"],"jobb_oldal",motor["pwm_decay_mode"]),h["gpio_chip"],motor["pwm_frequency_hz"],motor.get("pwm_backend", "lgpio"))
        if set(motor_output.pins) & set(encoder.counter_gpio.pins):
            raise ValueError("motor and encoder GPIO pins must be unique")
        sensors = _sensor_hardware_config(h, encoder, policy, navigation, p, imu_policy, resolved_control.lidar_safety.minimum_clearance_m, vision=vision)
        lidar_extrinsics = {name: p[name] for name in ("lidar_x_offset_m", "lidar_y_offset_m")}
        # Older planar captures do not claim a measured scan-plane height.
        lidar_extrinsics["lidar_z_offset_m"] = p.get("lidar_z_offset_m")
        _keys(c["lidar_pose"], {f.name for f in fields(LidarMatcherConfig)} - lidar_extrinsics.keys(), "lidar_pose")
        pose = _typed(LidarMatcherConfig, {**c["lidar_pose"], **lidar_extrinsics}, "lidar_pose")
        # Historical four-file configurations selected the Python driver before
        # provider fields existed. New SDK selection is explicit and strict.
        driver_values={"provider":"python_standard","sdk_library_path":None,"scan_mode":"Standard",
            "sdk_timestamp_uncertainty_ns":(20_000_000
                if c["lidar_driver"].get("provider") == "slamtec_sdk" else None),**c["lidar_driver"]}
        _keys(driver_values, {f.name for f in fields(RplidarC1Config)} - {"port", "baudrate", "minimum_distance_m", "maximum_distance_m"}, "lidar_driver")
        driver = _typed(RplidarC1Config, {**driver_values, **h["lidar"], "minimum_distance_m":pose.min_valid_distance_m, "maximum_distance_m":pose.max_valid_distance_m}, "lidar_driver")
        lr = _keys({"maximum_deskew_uncertainty_ns": 0, **c["lidar_runtime"]}, {"matcher_process_start_method", "matcher_process_ready_timeout_s", "matcher_stop_timeout_s", "latest_scan_queue_size", "latest_result_queue_size", "matcher_max_input_age_s", "driver_poll_hz", "global_backend", "maximum_deskew_uncertainty_ns"}, "lidar_runtime")
        hz = _typed(float,lr["driver_poll_hz"],"lidar_runtime.driver_poll_hz")
        if hz <= 0:
            raise ValueError("driver_poll_hz must be positive")
        lidar = NativeLidarPortConfig(driver, sensors.lidar_danger_zone_m, pose,
            poll_interval_s=1/hz, process_ready_timeout_s=_typed(float,lr["matcher_process_ready_timeout_s"],"matcher ready"),
            process_stop_timeout_s=_typed(float,lr["matcher_stop_timeout_s"],"matcher stop"),
            maximum_input_age_ns=round(_typed(float,lr["matcher_max_input_age_s"],"matcher input age")*1e9),
            maximum_result_age_ns=policy.lidar_maximum_result_age_ns,
            matcher_start_method=lr["matcher_process_start_method"], input_queue_capacity=lr["latest_scan_queue_size"], result_queue_capacity=lr["latest_result_queue_size"],
            global_backend=lr["global_backend"],
            global_pose_max_age_ns=resolved_control.admission.global_pose_max_age_ns,
            directional_policy=resolved_control.lidar_safety.directional_policy,
            maximum_deskew_uncertainty_ns=lr["maximum_deskew_uncertainty_ns"],
            safety_body_bounds_m=(p["footprint_center_x_m"] - p["footprint_length_m"]/2,
                                  p["footprint_center_x_m"] + p["footprint_length_m"]/2,
                                  -p["footprint_width_m"]/2, p["footprint_width_m"]/2))
        if lidar.global_backend == "slam_toolbox":
            # Backend identity is resolved once with the rest of the immutable
            # sensor configuration. Physical scan/safety ownership is unchanged.
            backend = replace(sensors.inputs.lidar_backend,
                global_backend="slam_toolbox", matcher_contract_id=SLAM_CONTRACT_ID,
                global_pose_max_age_ns=resolved_control.admission.global_pose_max_age_ns,
                matcher_confidence_model=SLAM_CONFIDENCE_MODEL,
                matcher_transport=SLAM_TRANSPORT,
                pose_measurement_variance=resolved_control.estimation.lidar_measurement_variance)
            source = replace(sensors.inputs.lidar_source,
                global_pose_max_age_ns=resolved_control.admission.global_pose_max_age_ns)
            sensors = replace(sensors, inputs=replace(sensors.inputs, lidar_backend=backend, lidar_source=source))
        tick_ns = _typed(int,runtime["tick_period_ns"],"runtime.tick_period_ns")
        _validate_temporal_invariants(
            tick_ns=tick_ns,
            control=resolved_control,
            sensor_policy=policy,
            lidar=lidar,
        )
        if p["nyomtav_szelesseg_m"] > p["footprint_width_m"]:
            raise ValueError("track width exceeds physical footprint width")
        if local["max_range_m"] > pose.max_valid_distance_m or local["min_range_m"] < pose.min_valid_distance_m:
            raise ValueError("local perception range exceeds LiDAR measurement range")
        physical = ResidentPhysicalRuntimeConfig(ResidentPhysicalControlConfig(
            ResidentLiveControlConfig(resolved_control, runtime["max_preflight_age_ns"],runtime["required_lidar_preflight_revisions"]), motor_output),
            sensors,tick_ns)
        return ResolvedRobotConfig(physical, lidar, _typed(RuntimeAffinityConfig,c["runtime_affinity"],"runtime_affinity"),edges,roomcruise,followperson)
