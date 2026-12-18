"""Closed navigation configuration, independent of legacy execution.

Historical rollout/world fields remain readable until their supported paths retire.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
from r2b4_motion.wheel_motion import WheelMotionLimits

@dataclass(frozen=True, slots=True)
class WorldModelConfig:
    # Existing fields stay first and in their original order for compatibility.
    max_track_age_ns: int
    local_costmap_resolution_m: float
    local_costmap_radius_m: float
    local_costmap_max_cell_age_ns: int
    local_costmap_max_cells: int
    local_costmap_max_points_per_scan: int
    person_tracking_enabled: bool
    # Compatibility-only fallback for historical captures that predate projected
    # person bearings. New live observations receive geometry from the vision owner.
    person_camera_horizontal_fov_rad: float | None
    person_camera_yaw_offset_rad: float | None
    person_lidar_max_skew_ns: int
    person_lidar_angular_margin_rad: float
    person_lidar_cluster_depth_m: float
    person_lidar_min_points: int
    person_track_max_association_distance_m: float
    person_track_max_speed_mps: float
    person_track_radius_m: float
    person_track_max_age_ns: int
    person_track_reacquire_max_age_ns: int

    # TEMPORAL-1 private implementation bounds. No public contract changes.
    pose_history_max_age_ns: int
    pose_history_max_samples: int
    pose_lookup_max_skew_ns: int
    scan_history_max_age_ns: int
    scan_history_max_scans: int
    occupancy_hit_increment: int
    occupancy_free_decrement: int
    occupancy_max_score: int
    person_track_alpha: float
    person_track_beta: float
    person_track_prediction_max_age_ns: int

    # TEMPORAL-2 structural local-memory bounds. Still L4-private.
    structural_memory_enabled: bool
    structural_max_age_ns: int
    structural_max_cells: int
    structural_hit_increment: int
    structural_free_decrement: int
    structural_max_score: int
    structural_confirm_score: int
    structural_deconfirm_score: int | None
    structural_confirm_min_hits: int
    structural_confirm_min_span_ns: int
    structural_clear_score: int
    structural_dynamic_mask_margin_m: float
    structural_dynamic_mask_min_speed_mps: float
    structural_dynamic_mask_max_tracks: int
    structural_max_position_variance: float
    global_coverage_resolution_m: float
    global_coverage_max_cells: int
    structural_max_yaw_variance: float
    continuity_translation_base_m: float
    continuity_translation_rate_mps: float
    continuity_yaw_base_rad: float
    continuity_yaw_rate_rad_s: float

    def __post_init__(self) -> None:
        for name in (
            "max_track_age_ns",
            "local_costmap_max_cell_age_ns",
            "person_lidar_max_skew_ns",
            "person_track_max_age_ns",
            "person_track_reacquire_max_age_ns",
            "pose_history_max_age_ns",
            "scan_history_max_age_ns",
            "structural_max_age_ns",
        ):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if self.person_track_reacquire_max_age_ns <= self.person_track_max_age_ns:
            raise ValueError("person_track_reacquire_max_age_ns must exceed active track max age")
        for name in ("pose_lookup_max_skew_ns", "person_track_prediction_max_age_ns", "structural_confirm_min_span_ns"):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value < 0:
                raise ValueError(f"{name} must be a non-negative integer")
        for name in (
            "local_costmap_resolution_m",
            "local_costmap_radius_m",
            "person_lidar_cluster_depth_m",
            "person_track_max_association_distance_m",
            "person_track_max_speed_mps",
            "person_track_radius_m",
            "structural_max_position_variance",
            "global_coverage_resolution_m",
            "structural_max_yaw_variance",
            "structural_dynamic_mask_margin_m",
            "structural_dynamic_mask_min_speed_mps",
            "continuity_translation_base_m",
            "continuity_translation_rate_mps",
            "continuity_yaw_base_rad",
            "continuity_yaw_rate_rad_s",
        ):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be finite and positive")
        for name in (
            "local_costmap_max_cells",
            "local_costmap_max_points_per_scan",
            "person_lidar_min_points",
            "pose_history_max_samples",
            "global_coverage_max_cells",
            "scan_history_max_scans",
            "occupancy_hit_increment",
            "occupancy_free_decrement",
            "occupancy_max_score",
            "structural_max_cells",
            "structural_hit_increment",
            "structural_free_decrement",
            "structural_max_score",
            "structural_confirm_score",
            "structural_confirm_min_hits",
            "structural_dynamic_mask_max_tracks",
        ):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if (
            not isinstance(self.structural_clear_score, int)
            or isinstance(self.structural_clear_score, bool)
            or self.structural_clear_score < 0
        ):
            raise ValueError("structural_clear_score must be a non-negative integer")
        if self.structural_confirm_score > self.structural_max_score:
            raise ValueError("structural_confirm_score cannot exceed structural_max_score")
        if self.structural_deconfirm_score is not None and (
            not isinstance(self.structural_deconfirm_score, int)
            or isinstance(self.structural_deconfirm_score, bool)
        ):
            raise ValueError("structural_deconfirm_score must be an integer or None")
        effective_deconfirm_score = (
            max(
                self.structural_clear_score,
                (self.structural_clear_score + self.structural_confirm_score) // 2,
            )
            if self.structural_deconfirm_score is None
            else self.structural_deconfirm_score
        )
        if not (
            self.structural_clear_score
            <= effective_deconfirm_score
            < self.structural_confirm_score
        ):
            raise ValueError(
                "structural scores must satisfy clear <= deconfirm < confirm"
            )
        if type(self.person_tracking_enabled) is not bool:
            raise TypeError("person_tracking_enabled must be bool")
        if type(self.structural_memory_enabled) is not bool:
            raise TypeError("structural_memory_enabled must be bool")
        if self.person_tracking_enabled and (
            self.person_camera_horizontal_fov_rad is None
            or self.person_camera_yaw_offset_rad is None
        ):
            raise ValueError("person tracking requires legacy camera projection fallback")
        if self.person_camera_horizontal_fov_rad is not None and (
            not math.isfinite(self.person_camera_horizontal_fov_rad)
            or not 0.0 < self.person_camera_horizontal_fov_rad < math.pi
        ):
            raise ValueError("person_camera_horizontal_fov_rad must be in (0, pi) or None")
        if self.person_camera_yaw_offset_rad is not None and not math.isfinite(
            self.person_camera_yaw_offset_rad
        ):
            raise ValueError("person_camera_yaw_offset_rad must be finite or None")
        if (
            not math.isfinite(self.person_lidar_angular_margin_rad)
            or not 0.0 <= self.person_lidar_angular_margin_rad < math.pi / 2.0
        ):
            raise ValueError("person_lidar_angular_margin_rad is outside its valid range")
        for name in ("person_track_alpha", "person_track_beta"):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not 0.0 < float(value) <= 1.0
            ):
                raise ValueError(f"{name} must be in (0, 1]")


@dataclass(frozen=True, slots=True)
class NavigationConfig:
    localization_recovery_timeout_ns: int
    # Recovery turn reference is independent of a zero operational wheel floor.
    # Keep captured numeric values for exact historical replay.
    localization_recovery_omega_rad_s: float
    localization_degraded_speed_scale: float
    localization_inflation_sigma: float
    localization_observability_weight: float
    max_world_freshness_ns: int
    obstacle_confidence_floor: float
    max_costmap_freshness_ns: int
    trajectory_replan_interval_ns: int
    # Preserve the nominal 10 Hz replan cadence at a 50 Hz control rate,
    # while guaranteeing cheap control ticks after an over-budget replan.
    trajectory_replan_min_tick_gap: int
    coverage_cell_size_m: float
    coverage_max_cells: int
    local_goal_distance_m: float
    local_goal_tolerance_m: float
    local_goal_max_age_ns: int
    local_goal_heading_samples: int
    rollout_linear_samples: int
    rollout_angular_samples: int
    rollout_horizon_ns: int
    rollout_step_count: int
    footprint_length_m: float
    footprint_width_m: float
    footprint_safety_margin_m: float
    clearance_score_cap_m: float
    progress_weight: float
    clearance_weight: float
    smoothness_weight: float
    novelty_weight: float
    # Minimum predicted normalized improvement required for a normal trajectory.
    # Progress may be translational or angular alignment toward the local goal.
    progress_viability_floor: float
    face_person_min_confidence: float
    face_person_align_tolerance_rad: float
    face_person_release_tolerance_rad: float
    follow_person_min_confidence: float
    follow_person_align_tolerance_rad: float
    follow_person_release_tolerance_rad: float
    follow_person_stand_off_m: float
    follow_person_distance_deadband_m: float
    follow_person_min_safe_distance_m: float
    follow_person_lost_hold_ns: int
    # Recovery is bounded, rotation-only and deterministic. The first search
    # step looks at the last known heading before sweeping either side.
    follow_person_search_timeout_ns: int
    follow_person_search_sweep_rad: float
    # Compatibility field only; search advancement is now yaw-completion-driven.
    follow_person_search_step_ns: int
    follow_person_search_yaw_tolerance_rad: float
    follow_person_pivot_enter_rad: float
    follow_person_hold_release_margin_m: float
    follow_person_slowdown_distance_m: float
    follow_person_minimum_follow_speed_mps: float
    follow_person_heading_min_factor: float
    # None preserves the acquisition threshold for configs without retention tuning.
    follow_person_retention_min_confidence: float | None
    # Search allows ideal travel time plus search_timeout_ns settling/stall slack,
    # under this hard cap even for very small operator angular-speed limits.
    follow_person_search_max_duration_ns: int

    planning_bucket_size_m: float
    local_escape_trigger_clearance_m: float
    local_escape_reverse_max_v_mps: float
    local_goal_novelty_weight: float
    local_goal_clearance_weight: float
    local_goal_forward_weight: float
    wheel_limits: WheelMotionLimits = WheelMotionLimits()
    minimum_planning_speed_mps: float = 0.0
    # Derived from the existing L9 policy / control-gap owner by the resolver.
    # Infinity defaults decode historical configs predating this forward edge.
    operational_max_v_mps: float = math.inf
    operational_max_omega_rad_s: float = math.inf
    operational_max_curvature_rad_per_m: float = math.inf
    motion_proof_horizon_ns: int = 250_000_000
    # Soft navigation envelope. L12 remains the independent hard safety gate.
    speed_clearance_enabled: bool = False
    speed_clearance_low_speed_mps: float = 0.20
    speed_clearance_high_speed_mps: float = 0.40
    speed_clearance_low_m: float = 0.18
    speed_clearance_high_m: float = 0.30
    speed_clearance_barrier_power: float = 2.0
    speed_clearance_penalty_weight: float = 0.0
    # EXPLORE-only adaptive waypoint range; NAVIGATE/FOLLOW keep local_goal_distance_m.
    explore_local_goal_min_distance_m: float = 0.60
    explore_local_goal_max_distance_m: float = 0.60
    explore_local_goal_distance_samples: int = 1
    explore_local_goal_distance_weight: float = 0.0
    # Axle-frame rectangle center; zero decodes historical centered captures.
    footprint_center_x_m: float = 0.0
    # Derived by composition/config from the optional global compute edge.
    global_planner_enabled: bool = False
    full_nav2_enabled: bool = False

    def __post_init__(self) -> None:
        if type(self.global_planner_enabled) is not bool or type(self.full_nav2_enabled) is not bool:
            raise TypeError("navigation backend flags must be bool")
        if self.global_planner_enabled and self.full_nav2_enabled:
            raise ValueError("Nav2 controller and legacy waypoint planner are exclusive")
        if (type(self.motion_proof_horizon_ns) is not int or self.motion_proof_horizon_ns <= 0
                or any(math.isnan(cap) or cap <= 0 for cap in (
                    self.operational_max_v_mps, self.operational_max_omega_rad_s,
                    self.operational_max_curvature_rad_per_m))):
            raise ValueError("invalid derived navigation motion envelope")
        if self.localization_recovery_timeout_ns <= 0 or not 0 < self.localization_degraded_speed_scale <= 1:
            raise ValueError("invalid localization recovery limits")
        omega = self.localization_recovery_omega_rad_s
        if (isinstance(omega, bool) or not isinstance(omega, (int, float))
                or not math.isfinite(omega) or omega <= 0):
            raise ValueError("localization recovery omega must be finite and positive")
        if not 0 < self.localization_inflation_sigma <= 5:
            raise ValueError("invalid localization preservation limits")
        for name in (
            "max_world_freshness_ns",
            "max_costmap_freshness_ns",
            "local_goal_max_age_ns",
        ):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value < 0:
                raise ValueError(f"{name} must be a non-negative integer")
        if (
            not isinstance(self.obstacle_confidence_floor, (int, float))
            or isinstance(self.obstacle_confidence_floor, bool)
            or not math.isfinite(self.obstacle_confidence_floor)
            or not 0.0 <= self.obstacle_confidence_floor <= 1.0
        ):
            raise ValueError("obstacle_confidence_floor must be in [0, 1]")
        for name in (
            "coverage_cell_size_m",
            "local_goal_distance_m",
            "local_goal_tolerance_m",
            "footprint_length_m",
            "footprint_width_m",
            "clearance_score_cap_m",
        ):
            value = getattr(self, name)
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be positive")
        if (isinstance(self.minimum_planning_speed_mps, bool)
                or not isinstance(self.minimum_planning_speed_mps, (int, float))
                or not math.isfinite(self.minimum_planning_speed_mps)
                or self.minimum_planning_speed_mps < 0.0):
            raise ValueError("minimum_planning_speed_mps must be finite and nonnegative")
        if (isinstance(self.footprint_center_x_m, bool)
                or not isinstance(self.footprint_center_x_m, (int, float))
                or not math.isfinite(self.footprint_center_x_m)
                or abs(self.footprint_center_x_m) > self.footprint_length_m / 2):
            raise ValueError("footprint center must keep the drive axle inside the body")
        if self.minimum_planning_speed_mps > self.wheel_limits.maximum_mps:
            raise ValueError("planner minimum exceeds calibrated maximum")
        if type(self.speed_clearance_enabled) is not bool:
            raise ValueError("speed_clearance_enabled must be boolean")
        for name in (
            "speed_clearance_low_speed_mps",
            "speed_clearance_high_speed_mps",
            "speed_clearance_low_m",
            "speed_clearance_high_m",
            "speed_clearance_barrier_power",
            "explore_local_goal_min_distance_m",
            "explore_local_goal_max_distance_m",
        ):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be finite and positive")
        if self.speed_clearance_high_speed_mps <= self.speed_clearance_low_speed_mps:
            raise ValueError("speed-clearance high speed must exceed low speed")
        if self.speed_clearance_high_m < self.speed_clearance_low_m:
            raise ValueError("speed-clearance high-speed clearance must not shrink")
        if self.speed_clearance_enabled and self.speed_clearance_low_m <= self.local_escape_trigger_clearance_m:
            raise ValueError("soft speed-clearance envelope must stay above the forward escape trigger")
        if self.speed_clearance_barrier_power < 1.0:
            raise ValueError("speed-clearance barrier power must be >= 1")
        if (
            isinstance(self.speed_clearance_penalty_weight, bool)
            or not isinstance(self.speed_clearance_penalty_weight, (int, float))
            or not math.isfinite(self.speed_clearance_penalty_weight)
            or self.speed_clearance_penalty_weight < 0.0
        ):
            raise ValueError("speed_clearance_penalty_weight must be finite and non-negative")
        if self.explore_local_goal_min_distance_m > self.explore_local_goal_max_distance_m:
            raise ValueError("EXPLORE local-goal minimum distance exceeds maximum")
        if (
            not isinstance(self.explore_local_goal_distance_samples, int)
            or isinstance(self.explore_local_goal_distance_samples, bool)
            or self.explore_local_goal_distance_samples <= 0
        ):
            raise ValueError("explore_local_goal_distance_samples must be a positive integer")
        if (
            isinstance(self.explore_local_goal_distance_weight, bool)
            or not isinstance(self.explore_local_goal_distance_weight, (int, float))
            or not math.isfinite(self.explore_local_goal_distance_weight)
            or self.explore_local_goal_distance_weight < 0.0
        ):
            raise ValueError("explore_local_goal_distance_weight must be finite and non-negative")
        if (
            not isinstance(self.footprint_safety_margin_m, (int, float))
            or isinstance(self.footprint_safety_margin_m, bool)
            or not math.isfinite(self.footprint_safety_margin_m)
            or self.footprint_safety_margin_m < 0.0
        ):
            raise ValueError("footprint_safety_margin_m cannot be negative")
        for name in (
            "coverage_max_cells",
            "local_goal_heading_samples",
            "rollout_linear_samples",
            "rollout_angular_samples",
            "rollout_horizon_ns",
            "rollout_step_count",
            "trajectory_replan_interval_ns",
            "trajectory_replan_min_tick_gap",
        ):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        candidate_count = self.rollout_linear_samples * self.rollout_angular_samples
        if not 30 <= candidate_count <= 60:
            raise ValueError("trajectory rollout must contain 30 to 60 candidates")
        if self.rollout_linear_samples < 2 or self.rollout_angular_samples < 3:
            raise ValueError("rollout axes do not provide enough samples")
        if self.rollout_horizon_ns < self.rollout_step_count:
            raise ValueError("rollout horizon must provide positive sample intervals")
        weights = (
            self.progress_weight,
            self.clearance_weight,
            self.smoothness_weight,
            self.novelty_weight,
        )
        if any(
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or value < 0.0
            or not math.isfinite(value)
            for value in weights
        ):
            raise ValueError("trajectory score weights must be finite and non-negative")
        if sum(weights) <= 0.0:
            raise ValueError("at least one trajectory score weight must be positive")
        local_goal_weights = (
            self.local_goal_novelty_weight,
            self.local_goal_clearance_weight,
            self.local_goal_forward_weight,
            self.explore_local_goal_distance_weight,
        )
        if any(
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or value < 0.0
            or not math.isfinite(value)
            for value in local_goal_weights
        ):
            raise ValueError("EXPLORE local-goal weights must be finite and non-negative")
        if sum(local_goal_weights) <= 0.0:
            raise ValueError("at least one EXPLORE local-goal weight must be positive")
        if (
            not isinstance(self.progress_viability_floor, (int, float))
            or isinstance(self.progress_viability_floor, bool)
            or not math.isfinite(self.progress_viability_floor)
            or not 0.0 <= self.progress_viability_floor <= 1.0
        ):
            raise ValueError("progress_viability_floor must be finite and in [0, 1]")
        if (
            not isinstance(self.face_person_min_confidence, (int, float))
            or isinstance(self.face_person_min_confidence, bool)
            or not math.isfinite(self.face_person_min_confidence)
            or not 0.0 <= self.face_person_min_confidence <= 1.0
        ):
            raise ValueError("face_person_min_confidence must be in [0, 1]")
        if (
            not isinstance(self.follow_person_min_confidence, (int, float))
            or isinstance(self.follow_person_min_confidence, bool)
            or not math.isfinite(self.follow_person_min_confidence)
            or not 0.0 <= self.follow_person_min_confidence <= 1.0
        ):
            raise ValueError("follow_person_min_confidence must be in [0, 1]")
        retention = self.follow_person_retention_min_confidence
        if retention is not None and (
            isinstance(retention, bool)
            or not isinstance(retention, (int, float))
            or not math.isfinite(retention)
            or not 0.0 < retention <= self.follow_person_min_confidence
        ):
            raise ValueError("follow_person_retention_min_confidence must be in (0, acquisition confidence]")
        for name in (
            "face_person_align_tolerance_rad",
            "face_person_release_tolerance_rad",
        ):
            value = getattr(self, name)
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
                or value <= 0.0
                or value >= math.pi
            ):
                raise ValueError(f"{name} must be in (0, pi)")
        if self.face_person_release_tolerance_rad <= self.face_person_align_tolerance_rad:
            raise ValueError(
                "face_person_release_tolerance_rad must exceed align tolerance"
            )
        for name in (
            "follow_person_align_tolerance_rad",
            "follow_person_release_tolerance_rad",
        ):
            value = getattr(self, name)
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
                or value <= 0.0
                or value >= math.pi
            ):
                raise ValueError(f"{name} must be in (0, pi)")
        if self.follow_person_release_tolerance_rad <= self.follow_person_align_tolerance_rad:
            raise ValueError(
                "follow_person_release_tolerance_rad must exceed align tolerance"
            )
        for name in (
            "follow_person_stand_off_m",
            "follow_person_min_safe_distance_m",
        ):
            value = getattr(self, name)
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be positive")
        if (
            not isinstance(self.follow_person_distance_deadband_m, (int, float))
            or isinstance(self.follow_person_distance_deadband_m, bool)
            or not math.isfinite(self.follow_person_distance_deadband_m)
            or self.follow_person_distance_deadband_m < 0.0
        ):
            raise ValueError("follow_person_distance_deadband_m cannot be negative")
        if (
            self.follow_person_min_safe_distance_m
            >= self.follow_person_stand_off_m - self.follow_person_distance_deadband_m
        ):
            raise ValueError(
                "follow person safe distance must stay below the stand-off deadband"
            )
        if (
            not isinstance(self.follow_person_lost_hold_ns, int)
            or isinstance(self.follow_person_lost_hold_ns, bool)
            or self.follow_person_lost_hold_ns <= 0
        ):
            raise ValueError("follow_person_lost_hold_ns must be a positive integer")
        for name in (
            "follow_person_search_timeout_ns",
            "follow_person_search_step_ns",
            "follow_person_search_max_duration_ns",
        ):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if self.follow_person_search_max_duration_ns < self.follow_person_search_timeout_ns:
            raise ValueError("follow_person_search_max_duration_ns must cover search timeout")
        if (
            not isinstance(self.follow_person_search_sweep_rad, (int, float))
            or isinstance(self.follow_person_search_sweep_rad, bool)
            or not math.isfinite(self.follow_person_search_sweep_rad)
            or not 0.0 < self.follow_person_search_sweep_rad < math.pi
        ):
            raise ValueError("follow_person_search_sweep_rad must be in (0, pi)")
        if (
            not isinstance(self.follow_person_search_yaw_tolerance_rad, (int, float))
            or isinstance(self.follow_person_search_yaw_tolerance_rad, bool)
            or not math.isfinite(self.follow_person_search_yaw_tolerance_rad)
            or not 0.0 < self.follow_person_search_yaw_tolerance_rad < math.pi
        ):
            raise ValueError("follow_person_search_yaw_tolerance_rad must be in (0, pi)")
        if (
            not isinstance(self.follow_person_pivot_enter_rad, (int, float))
            or isinstance(self.follow_person_pivot_enter_rad, bool)
            or not math.isfinite(self.follow_person_pivot_enter_rad)
            or self.follow_person_pivot_enter_rad <= 0.0
            or self.follow_person_pivot_enter_rad >= math.pi
        ):
            raise ValueError("follow_person_pivot_enter_rad must be in (0, pi)")
        if self.follow_person_pivot_enter_rad <= self.follow_person_release_tolerance_rad:
            raise ValueError(
                "follow_person_pivot_enter_rad must exceed release tolerance"
            )
        for name in (
            "follow_person_hold_release_margin_m",
            "follow_person_slowdown_distance_m",
            "follow_person_minimum_follow_speed_mps",
        ):
            value = getattr(self, name)
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(value)
                or value <= 0.0
            ):
                raise ValueError(f"{name} must be positive")
        if (
            not isinstance(self.follow_person_heading_min_factor, (int, float))
            or isinstance(self.follow_person_heading_min_factor, bool)
            or not math.isfinite(self.follow_person_heading_min_factor)
            or not 0.0 < self.follow_person_heading_min_factor <= 1.0
        ):
            raise ValueError("follow_person_heading_min_factor must be in (0, 1]")


@dataclass(frozen=True, slots=True)
class AsyncL6PlannerConfig:
    """Deterministic handoff policy; process placement is not layer state."""

    enabled: bool
    completion_inputs: bool
    request_timeout_ns: int
    # Legacy replay compatibility. New production handoffs use release_delay_ns.
    release_tick_gap: int
    max_plan_age_ns: int
    release_delay_ns: int | None
    # Missing delivery is a separate hard failure, not a computation deadline.
    transport_timeout_ns: int

    def __post_init__(self) -> None:
        if type(self.completion_inputs) is not bool:
            raise TypeError("completion_inputs must be bool")
        if type(self.request_timeout_ns) is not int or self.request_timeout_ns <= 0:
            raise ValueError("request_timeout_ns must be positive integer")
        if type(self.transport_timeout_ns) is not int or self.transport_timeout_ns <= self.request_timeout_ns:
            raise ValueError("transport_timeout_ns must exceed request_timeout_ns")
        if type(self.enabled) is not bool:
            raise TypeError("enabled must be bool")
        for value, name in (
            (self.release_tick_gap, "release_tick_gap"),
            (self.max_plan_age_ns, "max_plan_age_ns"),
        ):
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if self.release_delay_ns is not None:
            if (
                not isinstance(self.release_delay_ns, int)
                or isinstance(self.release_delay_ns, bool)
                or self.release_delay_ns <= 0
            ):
                raise ValueError("release_delay_ns must be a positive integer or None")
            if self.release_delay_ns >= self.max_plan_age_ns:
                raise ValueError(
                    "release_delay_ns must be shorter than max_plan_age_ns"
                )


@dataclass(frozen=True, slots=True)
class Nav2NavigationConfig:
    socket_path: str
    heartbeat_period_s: float = .05
    following_socket_path: str | None = None

    def __post_init__(self):
        if (not isinstance(self.socket_path, str) or not self.socket_path.startswith("/")
                or len(self.socket_path.encode()) > 100):
            raise ValueError("Nav2 socket requires a bounded absolute path")
        if (isinstance(self.heartbeat_period_s, bool)
                or not math.isfinite(self.heartbeat_period_s)
                or not .02 <= self.heartbeat_period_s <= .1):
            raise ValueError("Nav2 heartbeat period must be between 20 and 100 ms")
        if self.following_socket_path is not None and (not isinstance(self.following_socket_path, str)
                or not self.following_socket_path.startswith("/")
                or len(self.following_socket_path.encode()) > 100
                or self.following_socket_path == self.socket_path):
            raise ValueError("Following socket requires a separate bounded absolute path")


@dataclass(frozen=True, slots=True)
class Nav2PlannerConfig:
    socket_path: str
    request_timeout_s: float = .18
    max_map_age_s: float = 6.

    def __post_init__(self):
        if not isinstance(self.socket_path, str) or not self.socket_path.startswith("/") or len(self.socket_path.encode()) > 100:
            raise ValueError("Nav2 socket requires a bounded absolute path")
        for value in (self.request_timeout_s, self.max_map_age_s):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError("Nav2 deadlines must be finite and positive")
        if self.request_timeout_s > 1. or self.max_map_age_s > 30.:
            raise ValueError("Nav2 timeout/map age exceed bridge bounds")


@dataclass(frozen=True, slots=True)
class PlannerRecoveryPolicy:
    """Small bounded technical recovery budget for one worker-generation failure."""

    max_attempts: int = 3
    retry_backoff_ns: int = 50_000_000
    ready_timeout_s: float = 1.25

    def __post_init__(self) -> None:
        if (
            not isinstance(self.max_attempts, int)
            or isinstance(self.max_attempts, bool)
            or self.max_attempts <= 0
        ):
            raise ValueError("max_attempts must be a positive integer")
        if (
            not isinstance(self.retry_backoff_ns, int)
            or isinstance(self.retry_backoff_ns, bool)
            or self.retry_backoff_ns < 0
        ):
            raise ValueError("retry_backoff_ns must be a non-negative integer")
        if (
            isinstance(self.ready_timeout_s, bool)
            or not isinstance(self.ready_timeout_s, (int, float))
            or self.ready_timeout_s <= 0.0
        ):
            raise ValueError("ready_timeout_s must be positive")


