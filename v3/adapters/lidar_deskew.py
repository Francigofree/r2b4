"""Measurement-time SE(2) geometry at the process-owned LiDAR edge.

The immutable physical scan remains the safety/capture source. Only the common
local-perception/ROS geometry uses these laser-frame returns at scan midpoint.
"""
from __future__ import annotations

from bisect import bisect_left, bisect_right
import math

from .native_lidar_port import TimedPoseReference
from .rplidar_c1 import RplidarPoint


MAXIMUM_POSE_GAP_NS = 100_000_000


def se2_deskew_points(
    points: tuple[RplidarPoint, ...], *, scan_start_ns: int, scan_end_ns: int,
    measurement_ns: int, timestamp_uncertainty_ns: int | None,
    maximum_uncertainty_ns: int, poses: tuple[TimedPoseReference, ...],
    lidar_x_m: float, lidar_y_m: float,
    minimum_range_m: float, maximum_range_m: float,
) -> tuple[tuple[RplidarPoint, ...], str]:
    """Apply inverse(T_local_laser(mid)) * T_local_laser(ray) once.

    x/y interpolate linearly and yaw along its shortest arc between completed
    local poses, with no extrapolation. The entire uncertainty-expanded scan
    interval needs continuous, qualified odometry in one generation. Failure
    returns the original tuple atomically; the caller withholds that geometry.
    Receipt times and angle/rebin indices never supply measurement times.
    """
    if (type(timestamp_uncertainty_ns) is not int or timestamp_uncertainty_ns < 0
            or type(maximum_uncertainty_ns) is not int or maximum_uncertainty_ns < 0
            or timestamp_uncertainty_ns > maximum_uncertainty_ns):
        return points, "SCAN_TIME_UNBOUNDED"
    if not points or any(p.measurement_monotonic_ns is None for p in points):
        return points, "POINT_TIMING_UNAVAILABLE"
    times = tuple(p.measurement_monotonic_ns for p in points)
    if (not scan_start_ns <= measurement_ns <= scan_end_ns
            or measurement_ns != scan_start_ns + (scan_end_ns-scan_start_ns)//2
            or any(type(t) is not int or not scan_start_ns <= t <= scan_end_ns for t in times)
            or any(a > b for a, b in zip(times, times[1:]))):
        return points, "POINT_TIMING_INVALID"
    stamps = tuple(p.monotonic_ns for p in poses)
    if any(a >= b for a, b in zip(stamps, stamps[1:])):
        return points, "ODOMETRY_HISTORY_INVALID"
    start = scan_start_ns - timestamp_uncertainty_ns
    end = scan_end_ns + timestamp_uncertainty_ns
    lo, hi = bisect_right(stamps, start)-1, bisect_left(stamps, end)
    if lo < 0 or hi >= len(poses):
        return points, "ODOMETRY_BRACKET_UNAVAILABLE"
    support = poses[lo:hi+1]
    generation = support[0].generation
    if generation is None or any(p.generation != generation for p in support):
        return points, "ODOMETRY_GENERATION_MISMATCH"
    if any(not p.local_translation_valid or not p.heading_valid for p in support):
        return points, "ODOMETRY_QUALITY_UNAVAILABLE"
    if any(b.monotonic_ns-a.monotonic_ns > MAXIMUM_POSE_GAP_NS
           for a, b in zip(support, support[1:])):
        return points, "ODOMETRY_BRACKET_UNAVAILABLE"

    def pose_at(timestamp):
        index = bisect_left(stamps, timestamp, lo, hi+1)
        after = poses[index]
        if after.monotonic_ns == timestamp:
            return after.pose
        before = poses[index-1]
        fraction = (timestamp-before.monotonic_ns)/(after.monotonic_ns-before.monotonic_ns)
        yaw_delta = math.atan2(math.sin(after.yaw_rad-before.yaw_rad),
                               math.cos(after.yaw_rad-before.yaw_rad))
        return (before.x_m + fraction*(after.x_m-before.x_m),
                before.y_m + fraction*(after.y_m-before.y_m),
                before.yaw_rad + fraction*yaw_delta)

    ref_x, ref_y, ref_yaw = pose_at(measurement_ns)
    ref_c, ref_s = math.cos(ref_yaw), math.sin(ref_yaw)
    corrected = []
    for point, timestamp in zip(points, times):
        # A missing/invalid return never becomes an obstacle or free ray when
        # translating the sensor origin. Preserve it for downstream rejection.
        if point.quality <= 0 or not minimum_range_m <= point.distance_m <= maximum_range_m:
            corrected.append(point)
            continue
        x, y, yaw = pose_at(timestamp)
        angle = -math.radians(point.angle_deg)
        body_x = point.distance_m*math.cos(angle) + lidar_x_m
        body_y = point.distance_m*math.sin(angle) + lidar_y_m
        c, s = math.cos(yaw), math.sin(yaw)
        world_x = c*body_x-s*body_y + x-ref_x
        world_y = s*body_x+c*body_y + y-ref_y
        laser_x = ref_c*world_x+ref_s*world_y-lidar_x_m
        laser_y = -ref_s*world_x+ref_c*world_y-lidar_y_m
        corrected.append(RplidarPoint(
            # A tiny negative float modulo 360 can round to exactly 360.
            # Canonical polar angles are half-open, including the zero ray.
            ((-math.degrees(math.atan2(laser_y, laser_x))) % 360.) % 360.,
            math.hypot(laser_x, laser_y), point.quality,
            point.received_monotonic_ns, measurement_ns))
    return tuple(corrected), "APPLIED"
