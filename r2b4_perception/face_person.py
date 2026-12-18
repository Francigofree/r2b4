"""Angular person alignment at the independent perception edge.

This is the existing heading controller and FACE align/release hysteresis,
without a world model, path planner or motor capability.
"""
from __future__ import annotations

import math


class FacePersonPolicy:
    def __init__(self, *, align_tolerance_rad, release_tolerance_rad, heading_gain,
                 minimum_spin_rad_s):
        if (not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in
                (align_tolerance_rad, release_tolerance_rad))
                or not all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in
                    (heading_gain, minimum_spin_rad_s))
                or not align_tolerance_rad < release_tolerance_rad <= math.pi):
            raise ValueError("invalid person alignment policy")
        self.align, self.release, self.gain = align_tolerance_rad, release_tolerance_rad, heading_gain
        self.minimum_spin = minimum_spin_rad_s
        self.identity = None
        self.aligned = False

    def reset(self):
        self.identity, self.aligned = None, False

    def propose(self, target, pose, *, now_ns, maximum_omega_rad_s):
        if (target is None or pose is None or not target.measurement_ns <= now_ns < target.valid_until_ns
                or not 0 <= now_ns-pose.monotonic_ns < 600_000_000
                or type(maximum_omega_rad_s) not in (int, float)
                or not math.isfinite(maximum_omega_rad_s) or maximum_omega_rad_s <= 0):
            return None
        if target.track_id != self.identity:
            self.identity, self.aligned = target.track_id, False
        dx, dy = target.x_m-pose.x_m, target.y_m-pose.y_m
        angle = math.atan2(dy, dx)-pose.yaw_rad
        error = math.atan2(math.sin(angle), math.cos(angle))
        if self.aligned:
            if abs(error) > self.release:
                self.aligned = False
        elif abs(error) <= self.align:
            self.aligned = True
        omega = 0. if self.aligned else max(-maximum_omega_rad_s,
            min(maximum_omega_rad_s, math.copysign(max(self.minimum_spin,
                abs(self.gain*error)), error)))
        if not self.aligned and maximum_omega_rad_s < self.minimum_spin:
            return None
        return omega, self.aligned
