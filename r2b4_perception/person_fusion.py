"""ROI/range-cluster camera/LiDAR fusion, outside the motion runtime.

Like Autoware's ROI pointcloud refinement, keep separate radial surfaces inside
an image ROI. The temporal consumer chooses a surface before any points become
owned by that detection; a nearer unrelated return cannot hide all alternatives.
"""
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
    label: str = "person"
    camera_x_m: float = 0.0
    camera_y_m: float = 0.0

    def __post_init__(self):
        require_unit_interval(self.confidence, "person confidence")
        if not isinstance(self.label, str) or not 0 < len(self.label) <= 64:
            raise ValueError("invalid object label")
        require_finite(self.camera_x_m, "camera origin x")
        require_finite(self.camera_y_m, "camera origin y")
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


@dataclass(frozen=True, slots=True)
class PersonRangeCandidate:
    measurement: PersonSpatialMeasurement
    point_indices: tuple[int, ...]
    # Observed support extent, not a statistical confidence or extra gate.
    support_radius_m: float


@dataclass(frozen=True, slots=True)
class PersonDetectionCandidates:
    image_region: PersonImageRegion | None
    # Ordered by original range, nearest first. Alternatives are not people.
    candidates: tuple[PersonRangeCandidate, ...]


def localize_person_candidates(detections: tuple[PersonImageDetection, ...],
        points: tuple[tuple[float, float], ...], scan_pose: FusionPose,
        detection_pose: FusionPose, config: PersonFusionConfig, *, legacy_bearing=None,
        ) -> tuple[PersonDetectionCandidates, ...]:
    """Extract disjoint, bounded-depth radial surfaces for each image ROI.

    The depth bound is anchored at the first return in each surface: adjacent
    small range steps cannot chain a foreground person into a distant wall.
    Timestamps/poses remain those of the qualified original scan and image.
    """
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
        lidar_points.append((index, world_x, world_y, range_m, dx, dy))

    result: list[PersonDetectionCandidates] = []
    for detection in detections:
        # A camera ray starts at the calibrated optical center. Translating
        # it to the base origin is range-dependent, especially for near objects.
        camera_x = (math.cos(detection_pose.yaw_rad)*detection.camera_x_m
            - math.sin(detection_pose.yaw_rad)*detection.camera_y_m)
        camera_y = (math.sin(detection_pose.yaw_rad)*detection.camera_x_m
            + math.cos(detection_pose.yaw_rad)*detection.camera_y_m)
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
            if lower <= _wrapped_angle(math.atan2(point[5]-camera_y,
                point[4]-camera_x)-detection_pose.yaw_rad) <= upper
        ]
        candidates.sort(key=lambda item: (item[3], item[1], item[2], item[0]))
        region = None
        if detection.ymin is not None and detection.ymax is not None:
            region = PersonImageRegion(
                _wrapped_angle(detection_pose.yaw_rad + (left + right) / 2),
                abs(left - right), detection.ymin, detection.ymax,
            )
        surfaces = []
        start = 0
        while start < len(candidates):
            end = start+1
            maximum_range = candidates[start][3]+config.person_lidar_cluster_depth_m
            while end < len(candidates) and candidates[end][3] <= maximum_range:
                end += 1
            cluster = candidates[start:end]
            if len(cluster) >= config.person_lidar_min_points:
                measurement = PersonSpatialMeasurement(detection.confidence,
                    sum(point[1] for point in cluster)/len(cluster),
                    sum(point[2] for point in cluster)/len(cluster), region)
                surfaces.append(PersonRangeCandidate(measurement,
                    tuple(point[0] for point in cluster),
                    max(math.hypot(point[1]-measurement.x_m, point[2]-measurement.y_m)
                        for point in cluster)))
            start = end
        result.append(PersonDetectionCandidates(region, tuple(surfaces)))
    return tuple(result)


def localize_people(detections: tuple[PersonImageDetection, ...],
        points: tuple[tuple[float, float], ...], scan_pose: FusionPose,
        detection_pose: FusionPose, config: PersonFusionConfig, *, legacy_bearing=None,
        ) -> tuple[PersonSpatialMeasurement, ...]:
    """Legacy caller's nearest-surface policy over the shared ROI extractor."""
    used_points: set[int] = set()
    result = []
    for group in localize_person_candidates(detections, points, scan_pose,
            detection_pose, config, legacy_bearing=legacy_bearing):
        candidate = next((candidate for candidate in group.candidates
            if used_points.isdisjoint(candidate.point_indices)), None)
        if candidate is not None:
            used_points.update(candidate.point_indices)
            result.append(candidate.measurement)
    return tuple(result)

