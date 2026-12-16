"""Existing camera-bearing/LiDAR fusion, outside the motion runtime."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol
from .temporal_tracking import PersonImageRegion
from r2b4_orchestration.value_contracts import require_finite, require_unit_interval


def _wrapped_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class FusionPose(Protocol):
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True, slots=True)
class PersonFusionConfig:
    person_lidar_angular_margin_rad: float
    person_lidar_cluster_depth_m: float
    person_lidar_min_points: int

    def __post_init__(self):
        require_finite(self.person_lidar_angular_margin_rad, "person angular margin")
        require_finite(self.person_lidar_cluster_depth_m, "person cluster depth")
        if (type(self.person_lidar_min_points) is not int or self.person_lidar_min_points < 1
                or not math.isfinite(self.person_lidar_angular_margin_rad)
                or not 0 <= self.person_lidar_angular_margin_rad < math.pi/2
                or not math.isfinite(self.person_lidar_cluster_depth_m)
                or self.person_lidar_cluster_depth_m <= 0):
            raise ValueError("invalid person fusion configuration")


@dataclass(frozen=True, slots=True)
class PersonImageDetection:
    confidence: float
    xmin: float
    xmax: float
    ymin: float | None = None
    ymax: float | None = None
    left_bearing_rad: float | None = None
    right_bearing_rad: float | None = None

    def __post_init__(self):
        require_unit_interval(self.confidence, "person confidence")
        require_unit_interval(self.xmin, "person xmin")
        require_unit_interval(self.xmax, "person xmax")
        if self.xmin >= self.xmax or (self.ymin is None) != (self.ymax is None):
            raise ValueError("invalid person image extent")
        if self.ymin is not None:
            require_unit_interval(self.ymin, "person ymin")
            require_unit_interval(self.ymax, "person ymax")
            if self.ymin >= self.ymax:
                raise ValueError("invalid person vertical extent")
        if (self.left_bearing_rad is None) != (self.right_bearing_rad is None):
            raise ValueError("incomplete projected person bearings")
        if self.left_bearing_rad is not None:
            require_finite(self.left_bearing_rad, "person left bearing")
            require_finite(self.right_bearing_rad, "person right bearing")


@dataclass(frozen=True, slots=True)
class PersonSpatialMeasurement:
    confidence: float
    x_m: float
    y_m: float
    image_region: PersonImageRegion | None = None


def localize_people(detections: tuple[PersonImageDetection, ...],
        points: tuple[tuple[float, float], ...], scan_pose: FusionPose,
        detection_pose: FusionPose, config: PersonFusionConfig, *, legacy_bearing=None,
        ) -> tuple[PersonSpatialMeasurement, ...]:
    scan_cos = math.cos(scan_pose.yaw_rad)
    scan_sin = math.sin(scan_pose.yaw_rad)
    lidar_points: list[tuple[int, float, float, float, float]] = []
    for index, (local_x, local_y) in enumerate(points):
        world_x = scan_pose.x_m + scan_cos * local_x - scan_sin * local_y
        world_y = scan_pose.y_m + scan_sin * local_x + scan_cos * local_y
        dx = world_x - detection_pose.x_m
        dy = world_y - detection_pose.y_m
        range_m = math.hypot(dx, dy)
        if range_m <= 0.0:
            continue
        bearing = _wrapped_angle(math.atan2(dy, dx) - detection_pose.yaw_rad)
        lidar_points.append((index, world_x, world_y, range_m, bearing))

    used_points: set[int] = set()
    result: list[PersonSpatialMeasurement] = []
    for detection in detections:
        if detection.left_bearing_rad is None:
            left = legacy_bearing(detection.xmin)
            right = legacy_bearing(detection.xmax)
        else:
            if detection.right_bearing_rad is None:
                raise ValueError("projected person detection has incomplete bearing bounds")
            left = detection.left_bearing_rad
            right = detection.right_bearing_rad
        lower = min(left, right) - config.person_lidar_angular_margin_rad
        upper = max(left, right) + config.person_lidar_angular_margin_rad
        candidates = [
            point
            for point in lidar_points
            if point[0] not in used_points and lower <= point[4] <= upper
        ]
        if not candidates:
            continue
        candidates.sort(key=lambda item: (item[3], item[1], item[2], item[0]))
        nearest = candidates[0][3]
        cluster = tuple(
            point
            for point in candidates
            if point[3] <= nearest + config.person_lidar_cluster_depth_m
        )
        if len(cluster) < config.person_lidar_min_points:
            continue
        for point in cluster:
            used_points.add(point[0])
        world_x = sum(point[1] for point in cluster) / len(cluster)
        world_y = sum(point[2] for point in cluster) / len(cluster)
        region = None
        if detection.ymin is not None and detection.ymax is not None:
            region = PersonImageRegion(
                _wrapped_angle(detection_pose.yaw_rad + (left + right) / 2),
                abs(left - right), detection.ymin, detection.ymax,
            )
        result.append(PersonSpatialMeasurement(
            detection.confidence, world_x, world_y, region,
        ))
    return tuple(result)

