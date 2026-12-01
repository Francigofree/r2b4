"""Finite moving-ray acquisition; truth is used only to generate raw ranges.

Deskew consumes completed production odometry supplied separately by the plant.
It shares the production SE(2) implementation and never uses truth as a pose fix.
"""
from bisect import bisect_left
from collections import deque
import math

from v3.adapters.lidar_deskew import se2_deskew_points
from v3.adapters.native_lidar_port import TimedPoseReference
from v3.adapters.rplidar_c1 import RplidarPoint, RplidarScan


class RollingLidar:
    def __init__(self, duration_ns, start_ns):
        self.duration_ns = duration_ns
        self.truth = deque([(start_ns-duration_ns, 0., 0., 0.), (start_ns, 0., 0., 0.)], maxlen=256)
        self.odometry = deque(maxlen=64)
        self.applied = self.withheld = 0
        self.reason = "NO_SCAN"

    def remember_truth(self, now_ns, x, y, yaw):
        self.truth.append((now_ns, x, y, yaw))

    def remember_estimate(self, status):
        now = status.get('monotonic_ns')
        estimate = status.get('estimate', {})
        pose, quality = estimate.get('local_pose'), estimate.get('localization_quality', {})
        if (pose is None or now is None or self.odometry and now <= self.odometry[-1].monotonic_ns):
            return
        self.odometry.append(TimedPoseReference(now, pose['x_m'], pose['y_m'], pose['yaw_rad'],
            quality.get('generation'), quality.get('local_translation') in {'GOOD', 'DEGRADED'}
            and quality.get('local_pose_continuous') is True and not quality.get('pose_discontinuity'),
            quality.get('heading') == 'GOOD'))

    def acquire(self, world, config, *, revision, end_ns, start_ns, ray_count):
        begin = end_ns-self.duration_ns
        history = tuple(self.truth)
        stamps = tuple(row[0] for row in history)
        if begin < stamps[0] or end_ns > stamps[-1]:
            raise RuntimeError('rolling ray acquisition lacks physical truth brackets')
        points = []
        for i in range(ray_count):
            measured = begin + i*self.duration_ns//(ray_count-1)
            j = bisect_left(stamps, measured)
            if stamps[j] == measured:
                _, x, y, yaw = history[j]
            else:
                a, b = history[j-1], history[j]
                f = (measured-a[0])/(b[0]-a[0])
                x, y = a[1]+f*(b[1]-a[1]), a[2]+f*(b[2]-a[2])
                yaw = a[3]+f*math.atan2(math.sin(b[3]-a[3]), math.cos(b[3]-a[3]))
            c, s = math.cos(yaw), math.sin(yaw)
            cfg = config.matcher
            x, y = x+c*cfg.lidar_x_offset_m-s*cfg.lidar_y_offset_m, y+s*cfg.lidar_x_offset_m+c*cfg.lidar_y_offset_m
            angle = i*360./ray_count
            distance = world.ray(x, y, yaw-math.radians(angle), (measured-start_ns)/1e9)
            quality = 20 if config.driver.minimum_distance_m <= distance <= config.driver.maximum_distance_m else 0
            points.append(RplidarPoint(angle, distance, quality, measured, measured))
        return RplidarScan(revision=revision, captured_monotonic_ns=end_ns,
            scan_start_monotonic_ns=begin, scan_end_monotonic_ns=end_ns,
            measurement_monotonic_ns=begin+(end_ns-begin)//2,
            points=tuple(points), time_source='MEASUREMENT_MONOTONIC', timestamp_uncertainty_ns=0)

    def correct(self, raw, config):
        points, self.reason = se2_deskew_points(raw.raw_scan,
            scan_start_ns=raw.scan_start_monotonic_ns, scan_end_ns=raw.scan_end_monotonic_ns,
            measurement_ns=raw.measurement_monotonic_ns,
            timestamp_uncertainty_ns=raw.summary['timestamp_uncertainty_ns'],
            maximum_uncertainty_ns=config.maximum_deskew_uncertainty_ns,
            poses=tuple(self.odometry), lidar_x_m=config.matcher.lidar_x_offset_m,
            lidar_y_m=config.matcher.lidar_y_offset_m,
            minimum_range_m=config.driver.minimum_distance_m, maximum_range_m=config.driver.maximum_distance_m)
        return points if self.reason == 'APPLIED' else None
