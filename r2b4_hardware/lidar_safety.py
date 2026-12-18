"""Directional safety reduction, executed once at the LiDAR acquisition edge."""

from __future__ import annotations

import math

from r2b4_motion.contracts.lidar import (
    LIDAR_DIRECTIONS, LidarCoveragePolicy, LidarSafetyEvidence, LidarSectorEvidence,
)
from r2b4_hardware.lidar_geometry import body_clearance_m, lidar_point_xy


def directional_safety_evidence(scan, config) -> LidarSafetyEvidence:
    policy = config.directional_policy or LidarCoveragePolicy()
    bounds = config.safety_body_bounds_m
    if bounds is not None and not (
        bounds[0] < config.matcher.lidar_x_offset_m < bounds[1]
        and bounds[2] < config.matcher.lidar_y_offset_m < bounds[3]
    ):
        raise ValueError("directional safety requires the LiDAR origin inside the body")
    # Keep acquisition order; only a separate angle copy is sorted for gaps.
    valid = tuple(p for p in scan.points if p.quality >= policy.minimum_quality
                  and config.driver.minimum_distance_m <= p.distance_m <= config.driver.maximum_distance_m)
    distances = {}
    for point in valid:
        xy = lidar_point_xy(math.radians(point.angle_deg), point.distance_m,
                           config.matcher.lidar_x_offset_m, config.matcher.lidar_y_offset_m)
        distances[id(point)] = point.distance_m if bounds is None else body_clearance_m(*xy, bounds)
    sectors = []
    # Sensor angles are CW. These hemispheres include both boundaries and
    # overlap at the corners; coverage never depends on measured range.
    centers = (0., 180., 270., 90.)
    for direction, center in zip(LIDAR_DIRECTIONS, centers):
        support = []
        for point in valid:
            angle = (point.angle_deg - center + 180.) % 360. - 180.
            if -90. <= angle <= 90.:
                support.append((angle, point))
        angles = sorted({a for a, _ in support})
        boundaries = [-90., *angles, 90.]
        gap = max(b - a for a, b in zip(boundaries, boundaries[1:]))
        times = tuple(p.measurement_monotonic_ns for _, p in support)
        timed = bool(times) and all(t is not None for t in times)
        sectors.append(LidarSectorEvidence(direction, len(angles), gap,
            min((distances[id(p)] for _, p in support), default=0.),
            min(times) if timed else None, max(times) if timed else None))
    return LidarSafetyEvidence(scan.revision, scan.generation,
        scan.scan_start_monotonic_ns, scan.scan_end_monotonic_ns,
        scan.time_source, scan.timestamp_uncertainty_ns,
        "BODY_OUTLINE" if bounds is not None else "LIDAR_ORIGIN", policy, tuple(sectors))
