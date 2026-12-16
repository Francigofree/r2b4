"""Bounded, passive Nav2 diagnostics in the existing ROS edge and observers.

ROS payloads never enter V3's control interpreter. The bridge's existing atomic
status snapshot is a latest-state observation edge, not a reliable ROS bag.
Source times, truncation and missed snapshots remain explicit in capture.
"""
from __future__ import annotations

from collections import Counter, OrderedDict, deque
import json
import math
from pathlib import Path
import sys
import threading
import time

from v3.lidar_geometry import body_clearance_m
from v3.adapters.nav2_navigation import SENSOR_MAX_AGE_NS
from v3.contracts import GLOBAL_FRAME_ID


NAV2_OBSERVATION_TOPIC = "v3.nav2_observation"
FOLLOWING_OBSERVATION_TOPIC = "v3.following_observation"
NAV2_OBSERVATION_SCHEMA = "R2B4_NAV2_OBSERVATION_V1"
NAV2_SAMPLE_PERIOD_NS = 200_000_000
_RATE_WINDOW_NS = 2_000_000_000
_MAX_STATUS_BYTES = 131_072
# The bounded motion/recovery rings and two costmap windows can together exceed
# 128 KiB. This reader runs only in the capture sidecar, never the control tick.
_MAX_NAV2_STATUS_BYTES = 262_144
_MAX_DIAGNOSTICS = 16
_MAX_VALUES = 8
_MAX_VISITED_CELLS = 65_536


def _age(now, source):
    return now-source if type(source) is int and 0 < source <= now else None


class Nav2StatusWriter:
    """One immutable latest JSON snapshot; SD-card I/O cannot stall ROS polling.

    This writes only the existing passive observation file. No ROS objects,
    callbacks, command state or navigation authority crosses this thread.
    """

    def __init__(self, path, *, file_mode=None):
        self.path = Path(path)
        self._file_mode = file_mode
        self._condition = threading.Condition()
        self._pending = None
        self._closing = False
        self._stats = dict(submitted=0, written=0, superseded=0, errors=0,
            last_error=None, max_write_wall_ns=0, in_flight_started_ns=None,
            last_success_ns=None, written_sequence=0)
        self._thread = threading.Thread(target=self._run, name="nav2-status", daemon=True)
        self._thread.start()

    def publish(self, encoded):
        with self._condition:
            if self._closing:
                raise RuntimeError("Nav2 status writer already closed")
            self._stats["submitted"] += 1
            self._stats["superseded"] += int(self._pending is not None)
            self._pending = encoded, self._stats["submitted"]
            self._condition.notify()

    def snapshot(self):
        with self._condition:
            return dict(self._stats, pending=self._pending is not None,
                running=self._thread.is_alive())

    def _run(self):
        temporary = self.path.with_suffix(".tmp")
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending is not None or self._closing)
                if self._pending is None:
                    return
                (encoded, sequence), self._pending = self._pending, None
                started = time.monotonic_ns()
                self._stats["in_flight_started_ns"] = started
            error = None
            try:
                temporary.write_text(encoded)
                if self._file_mode is not None:
                    temporary.chmod(self._file_mode)
                temporary.replace(self.path)
            except OSError as exc:
                error = f"{type(exc).__name__}:{exc}"[:192]
            with self._condition:
                self._stats["max_write_wall_ns"] = max(
                    self._stats["max_write_wall_ns"], time.monotonic_ns()-started)
                self._stats["written" if error is None else "errors"] += 1
                self._stats["last_error"] = error
                self._stats["in_flight_started_ns"] = None
                if error is None:
                    self._stats.update(last_success_ns=time.monotonic_ns(), written_sequence=sequence)
                first_error = error is not None and self._stats["errors"] == 1
            if first_error:
                print(f"Nav2 observation write failed: {error}", file=sys.stderr, flush=True)

    def close(self):
        with self._condition:
            self._closing = True
            self._condition.notify()
        self._thread.join(timeout=1.)
        return not self._thread.is_alive()


class Nav2Telemetry:
    """ROS-local counters and sampled geometry; no navigation/safety authority."""

    def __init__(self, generation, ros_offset_ns, *, body_bounds_m=None, lidar_xy_m=None):
        self.generation, self.ros_offset_ns = generation, ros_offset_ns
        if body_bounds_m is not None:
            if (len(body_bounds_m) != 4 or lidar_xy_m is None or len(lidar_xy_m) != 2
                    or any(not isinstance(value, (int, float)) or not math.isfinite(value)
                           for value in (*body_bounds_m, *lidar_xy_m))
                    or not -1 <= body_bounds_m[0] < body_bounds_m[1] <= 1
                    or not -1 <= body_bounds_m[2] < body_bounds_m[3] <= 1
                    or any(abs(value) > 1 for value in lidar_xy_m)):
                raise ValueError("invalid bounded robot observation geometry")
        self.body_bounds_m, self.lidar_xy_m = body_bounds_m, lidar_xy_m
        self.sequence = 0
        self.commands = deque(maxlen=256)
        self.command_count = self.command_stops = self.measured_stops = 0
        self._command_moving = self._measured_moving = None
        self.scan = None
        self.odometry = None
        self.errors = deque(maxlen=8)
        self.error_count = 0
        self.diagnostics = OrderedDict()
        self.diagnostics_truncated = 0
        self.visited = set()
        self.coverage_truncated = False
        self.distance_m = 0.0
        self.previous_pose = None
        self.latest = None
        self.maps = {}
        self.map_summaries = {}
        self.path = None
        self.recovery_events = deque(maxlen=16)
        self.recovery_event_count = 0
        self.recovery_source_events_truncated = 0
        self.recovery_feedback = None
        self.scan_map_pose = None
        self.local_pose = None
        self.controller_error_counts = {}
        self.controller_errors = deque(maxlen=16)
        self.raw_command = None
        self.raw_command_count = 0
        self.motion_evidence = None
        self.callback_timings = {key: deque(maxlen=64) for key in ("scan", "odometry", "command")}

    def observe_callback(self, kind, measured, callback, info, *, wall_ns):
        """Passive DDS/queue evidence; never changes a command's source time."""
        offset = wall_ns-callback
        def stamp(name):
            value = info.get(name, 0) if isinstance(info, dict) else getattr(info, name, 0)
            mapped = value-offset
            return mapped if value > 0 and 0 < mapped <= callback else None
        sent, received = stamp("source_timestamp"), stamp("received_timestamp")
        valid = sent is not None and received is not None and sent <= received
        self.callback_timings[kind].append({"measurement_ns": measured,
            "callback_ns": callback, "dds_sent_ns": sent, "dds_received_ns": received,
            "measurement_age_ns": _age(callback, measured),
            "measurement_to_send_ns": None if sent is None or sent < measured else sent-measured,
            "dds_transport_ns": received-sent if valid else None,
            "callback_queue_ns": None if received is None else callback-received,
            "dds_timestamp_valid": valid})

    def callback_latency(self):
        result = {}
        for kind, rows in self.callback_timings.items():
            summary = {"count": len(rows), "capacity": 64, "last": dict(rows[-1]) if rows else None}
            for key in ("measurement_age_ns", "measurement_to_send_ns", "dds_transport_ns", "callback_queue_ns"):
                values = sorted(row[key] for row in rows if row[key] is not None)
                summary[key] = {"count": len(values), "max": max(values) if values else None,
                    "p95": values[min(len(values)-1, math.ceil(.95*len(values))-1)] if values else None}
            result[kind] = summary
        return result

    def observe_motion_evidence(self, payload, received):
        if len(payload) > 32768:
            return
        try:
            row = json.loads(payload)
            if (row.get("schema") != "r2b4.motion_evidence.v1"
                    or not isinstance(row.get("events"), list) or len(row["events"]) > 16):
                return
            for event in row["events"]:
                event["measurement_monotonic_ns"] = event["measurement_ros_ns"]-self.ros_offset_ns
            self.motion_evidence = dict(row, observer_received_monotonic_ns=received)
        except (ValueError, TypeError, KeyError):
            return

    def observe_ros_error(self, message, received):
        if message.name not in ("controller_server", "RPPPathHandler", "tf_help"):
            return
        description = message.msg.lower()
        # ControllerServer logs the original NoValidControl cause at WARN,
        # then only the generic patience timeout at ERROR. Keep those causes
        # in the existing bounded ring; routine rate warnings stay excluded.
        if message.level < 40 and (message.level < 30 or not any(
                term in description for term in ("collision", "transform", "extrapolat", "no valid control"))):
            return
        kind = "TF_ERROR" if ("transform" in description or "extrapolat" in description) else (
            "COLLISION" if "collision" in description else "OTHER")
        self.controller_error_counts[kind] = self.controller_error_counts.get(kind, 0)+1
        self.controller_errors.append({"kind": kind, "node": message.name,
            "level": message.level,
            "measurement_monotonic_ns": message.stamp.sec*1_000_000_000+message.stamp.nanosec-self.ros_offset_ns,
            "observer_received_monotonic_ns": received, "message": message.msg[:192]})

    def _scan_alignment(self, now):
        message = self.maps.get("slam")
        if message is None or self.scan is None or self.scan_map_pose is None:
            return {"available": False}
        measured, scan = self.scan
        pose_ns, pose = self.scan_map_pose
        if pose_ns != measured or not 0 <= now-measured <= SENSOR_MAX_AGE_NS:
            return {"available": False, "measurement_monotonic_ns": measured}
        info = message.info
        origin = info.origin
        if abs(origin.orientation.x)+abs(origin.orientation.y)+abs(origin.orientation.z) > 1e-6:
            return {"available": False, "reason": "ROTATED_MAP_ORIGIN"}
        x, y, yaw = pose
        cosine, sine = math.cos(yaw), math.sin(yaw)
        known = unknown = hits = total = 0
        # Fixed work and original scan-time TF. This is map consistency, not
        # independent localization ground truth or a collision proof.
        for index in range(0, len(scan.ranges), max(1, math.ceil(len(scan.ranges)/96))):
            distance = scan.ranges[index]
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = scan.angle_min+index*scan.angle_increment
            lx, ly = distance*math.cos(angle), distance*math.sin(angle)
            if self.lidar_xy_m is not None:
                lx, ly = lx+self.lidar_xy_m[0], ly+self.lidar_xy_m[1]
            mx, my = x+cosine*lx-sine*ly, y+sine*lx+cosine*ly
            cx = math.floor((mx-origin.position.x)/info.resolution)
            cy = math.floor((my-origin.position.y)/info.resolution)
            total += 1
            if not (0 <= cx < info.width and 0 <= cy < info.height) or message.data[cy*info.width+cx] < 0:
                unknown += 1
                continue
            known += 1
            hits += int(any(message.data[j*info.width+i] >= 65
                for j in range(max(0, cy-1), min(info.height, cy+2))
                for i in range(max(0, cx-1), min(info.width, cx+2))))
        return {"available": True, "measurement_monotonic_ns": measured,
            "pose_measurement_monotonic_ns": pose_ns,
            "map_measurement_monotonic_ns": self.map_summaries["slam"]["measurement_monotonic_ns"],
            "sampled_returns": total, "known_endpoints": known, "unknown_endpoints": unknown,
            "occupied_neighbour_hits": hits, "occupied_neighbour_ratio": hits/known if known else None,
            "neighbour_radius_cells": 1, "basis": "scan_time_tf_against_slam_map_not_ground_truth"}

    def observe_map(self, message, measured, kind):
        """Retain ROS-local geometry; only a bounded patch leaves this edge."""
        self.maps[kind] = message
        counts = Counter(message.data)
        costmap = kind in ("global_costmap", "local_costmap")
        origin = message.info.origin
        q = origin.orientation
        self.map_summaries[kind] = {"measurement_monotonic_ns": measured,
            "frame_id": message.header.frame_id, "width": message.info.width,
            "height": message.info.height, "resolution_m": message.info.resolution,
            "cell_count": len(message.data),
            "origin_x_m": origin.position.x, "origin_y_m": origin.position.y,
            "origin_yaw_rad": math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
            "encoding": "nav2_costmap_occupancy_grid" if costmap else "slam_occupancy_grid",
            "timestamp_basis": "map_header_stamp",
            "unknown_cells": sum(count for value, count in counts.items() if value < 0),
            "free_cells": counts[0],
            "occupied_cells": sum(count for value, count in counts.items() if value >= 65),
            "occupied_cells_semantics": "legacy_ge_65_includes_inflation" if costmap else "occupancy_ge_65"}
        if costmap:
            # Nav2's OccupancyGrid visualization is not SLAM probability:
            # 1..98 are scaled costs, 99 inscribed, 100 lethal, -1 unknown.
            self.map_summaries[kind].update(
                inflated_cells=sum(count for value, count in counts.items() if 1 <= value <= 98),
                inscribed_cells=counts[99], lethal_cells=counts[100])

    def observe_path(self, message, measured):
        count = len(message.poses)
        # Equally spaced original indices, including both endpoints. No
        # interpolation, and no second route planner in the observer.
        kept = min(32, count)
        indices = [round(i*(count-1)/max(1, kept-1)) for i in range(kept)]
        self.path = {"measurement_monotonic_ns": measured, "frame_id": message.header.frame_id,
            "pose_count": count, "truncated": count > 32,
            "points": [[message.poses[i].pose.position.x, message.poses[i].pose.position.y] for i in indices]}

    def observe_recovery(self, message, received):
        # Nav2 owns all behavior state; these are passive bounded transitions.
        self.recovery_source_events_truncated += max(0, len(message.event_log)-64)
        for event in message.event_log[:64]:
            if event.node_name not in ("Wait", "Spin", "BackUp", "BackUpThenTurn", "RoomCruiseRecovery"):
                continue
            self.recovery_event_count += 1
            self.recovery_events.append({"node": event.node_name,
                "previous": event.previous_status, "status": event.current_status,
                "node_uid": event.uid,
                "bt_event_timestamp_ns": event.timestamp.sec*1_000_000_000+event.timestamp.nanosec,
                "bt_event_clock": "upstream_unspecified",
                "observer_received_monotonic_ns": received})

    def _map_window(self, robot_pose, kind="global_costmap", pose_ns=None):
        message = self.maps.get(kind)
        if message is None or robot_pose is None:
            return None
        info = message.info
        q = info.origin.orientation
        if abs(q.x)+abs(q.y)+abs(q.z) > 1e-6 or abs(q.w-1) > 1e-6:
            return None
        cx = math.floor((robot_pose[0]-info.origin.position.x)/info.resolution)
        cy = math.floor((robot_pose[1]-info.origin.position.y)/info.resolution)
        x0, y0 = max(0, cx-20), max(0, cy-20)
        x1, y1 = min(info.width, cx+21), min(info.height, cy+21)
        if x1 <= x0 or y1 <= y0:
            return None
        return {**self.map_summaries[kind],
            "summary_scope": "full_source_grid",
            "source_width": info.width, "source_height": info.height,
            "window_cell_count": (x1-x0)*(y1-y0),
            "origin_x_m": info.origin.position.x+x0*info.resolution,
            "origin_y_m": info.origin.position.y+y0*info.resolution,
            "width": x1-x0, "height": y1-y0, "meaning": f"actual_nav2_{kind}_occupancy_encoding",
            "robot_pose_in_frame": list(robot_pose), "pose_measurement_monotonic_ns": pose_ns,
            "robot_in_bounds": 0 <= cx < info.width and 0 <= cy < info.height,
            "window_truncated": (x1-x0)*(y1-y0) < info.width*info.height,
            "cells": [int(message.data[y*info.width+x]) for y in range(y0, y1) for x in range(x0, x1)]}

    def observe_scan(self, message, measured):
        # Keep only the already validated latest ROS scan. Geometry is inspected
        # once per 5 Hz observation, never on V3's 50 Hz control path.
        self.scan = measured, message

    def observe_odometry(self, message, measured):
        twist = message.twist.twist
        self.odometry = {"measurement_monotonic_ns": measured,
            "v_mps": float(twist.linear.x), "omega_rad_s": float(twist.angular.z)}
        moving = abs(twist.linear.x) > .005 or abs(twist.angular.z) > .02
        self.measured_stops += int(self._measured_moving is True and not moving)
        self._measured_moving = moving

    def observe_command(self, message, measured, received):
        v, omega = message.twist.linear.x, message.twist.angular.z
        if not (0 < measured <= received and math.isfinite(v) and math.isfinite(omega)):
            return
        self.commands.append((measured, received, float(v), float(omega)))
        self.command_count += 1
        moving = abs(v) > .005 or abs(omega) > .02
        self.command_stops += int(self._command_moving is True and not moving)
        self._command_moving = moving

    def observe_raw_command(self, message, measured, received):
        v, omega = message.twist.linear.x, message.twist.angular.z
        if 0 < measured <= received and math.isfinite(v) and math.isfinite(omega):
            self.raw_command_count += 1
            self.raw_command = {"measurement_monotonic_ns": measured,
                "v_mps": float(v), "omega_rad_s": float(omega)}

    def record_error(self, now, kind, code=0, message="", goal_id=None):
        self.error_count += 1
        self.errors.append({"measurement_monotonic_ns": now, "kind": str(kind)[:64],
            "code": int(code), "message": str(message)[:192], "goal_id": goal_id})

    def observe_diagnostics(self, message, received):
        source = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec-self.ros_offset_ns
        self.diagnostics_truncated += max(0, len(message.status)-_MAX_DIAGNOSTICS)
        for status in message.status[:_MAX_DIAGNOSTICS]:
            name = status.name[:128]
            self.diagnostics.pop(name, None)
            if len(self.diagnostics) == _MAX_DIAGNOSTICS:
                self.diagnostics.popitem(last=False)
                self.diagnostics_truncated += 1
            truncated = max(0, len(status.values)-_MAX_VALUES)
            self.diagnostics_truncated += truncated
            level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
            self.diagnostics[name] = {"name": name, "level": level,
                "message": status.message[:192], "hardware_id": status.hardware_id[:64],
                "measurement_monotonic_ns": source, "received_monotonic_ns": received,
                "values": [{"key": item.key[:64], "value": item.value[:128]}
                           for item in status.values[:_MAX_VALUES]],
                "values_truncated": truncated}

    def _rate(self, now):
        rows = [row for row in self.commands if 0 <= now-row[1] <= _RATE_WINDOW_NS]
        source_gaps = [b[0]-a[0] for a, b in zip(rows, rows[1:])]
        receipt_gaps = [b[1]-a[1] for a, b in zip(rows, rows[1:])]
        source_duration = rows[-1][0]-rows[0][0] if len(rows) > 1 else 0
        receipt_duration = rows[-1][1]-rows[0][1] if len(rows) > 1 else 0
        latest = self.commands[-1] if self.commands else None
        return {"expected_hz": 20.0, "window_ns": _RATE_WINDOW_NS,
            "sample_count": len(rows), "total_count": self.command_count,
            "source_hz": (len(rows)-1)*1e9/source_duration if source_duration > 0 else None,
            "receipt_hz": (len(rows)-1)*1e9/receipt_duration if receipt_duration > 0 else None,
            "source_max_gap_ns": max(source_gaps, default=None),
            "receipt_max_gap_ns": max(receipt_gaps, default=None),
            "source_nonincreasing_count": sum(gap <= 0 for gap in source_gaps),
            "last_command_age_ns": None if latest is None else _age(now, latest[0]),
            "last_receipt_age_ns": None if latest is None else _age(now, latest[1]),
            "measurement_monotonic_ns": None if latest is None else latest[0],
            "v_mps": None if latest is None else latest[2],
            "omega_rad_s": None if latest is None else latest[3],
            "stop_count": self.command_stops}

    def _walls(self):
        if self.scan is None:
            return None
        measured, scan = self.scan
        result = {"measurement_monotonic_ns": measured,
            "basis": "physical_body_outline" if self.body_bounds_m is not None else "laser_origin",
            "meaning": "shortest_LiDAR_observed_return_distance_not_fitted_wall",
            "front_m": None, "rear_m": None, "left_m": None, "right_m": None,
            "minimum_m": None, "valid_return_count": 0}
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = scan.angle_min+index*scan.angle_increment
            x, y = distance*math.cos(angle), distance*math.sin(angle)
            if self.body_bounds_m is None:
                clearance = distance
            else:
                x += self.lidar_xy_m[0]
                y += self.lidar_xy_m[1]
                clearance = body_clearance_m(x, y, self.body_bounds_m)
            side = ("front_m" if x >= 0 else "rear_m") if abs(x) >= abs(y) else (
                "left_m" if y >= 0 else "right_m")
            for key in (side, "minimum_m"):
                result[key] = clearance if result[key] is None else min(result[key], clearance)
            result["valid_return_count"] += 1
        return result

    def _coverage(self, robot_pose, measured, now):
        resolution = .10
        age = _age(now, measured)
        if (robot_pose is not None and self.body_bounds_m is not None
                and len(robot_pose) == 3 and all(math.isfinite(value) for value in robot_pose)
                and age is not None and age <= SENSOR_MAX_AGE_NS
                and (self.previous_pose is None or measured > self.previous_pose[2])):
            x, y, yaw = robot_pose
            previous = self.previous_pose
            if previous is not None:
                displacement = math.hypot(x-previous[0], y-previous[1])
                elapsed = (measured-previous[2])/1e9
                if 0 < elapsed <= 1 and displacement <= max(.10, elapsed*1.0):
                    self.distance_m += displacement
            self.previous_pose = x, y, measured
            rear, front, right, left = self.body_bounds_m
            cosine, sine = math.cos(yaw), math.sin(yaw)
            radius = math.hypot(max(abs(rear), abs(front)), max(abs(right), abs(left)))
            # At 10 cm resolution the physical 36 cm body needs <= 81 centers.
            # Bounds originate in the resolved robot geometry, not ROS padding.
            for ix in range(math.floor((x-radius)/resolution), math.floor((x+radius)/resolution)+1):
                for iy in range(math.floor((y-radius)/resolution), math.floor((y+radius)/resolution)+1):
                    dx, dy = (ix+.5)*resolution-x, (iy+.5)*resolution-y
                    local_x, local_y = cosine*dx+sine*dy, -sine*dx+cosine*dy
                    if rear <= local_x <= front and right <= local_y <= left:
                        if len(self.visited) < _MAX_VISITED_CELLS:
                            self.visited.add((ix, iy))
                        elif (ix, iy) not in self.visited:
                            self.coverage_truncated = True
        return {"frame_id": GLOBAL_FRAME_ID, "measurement_monotonic_ns": measured,
            "pose": robot_pose, "distance_m": self.distance_m,
            "footprint_raster_area_m2": len(self.visited)*resolution*resolution,
            "resolution_m": resolution, "visited_cell_count": len(self.visited),
            "truncated": self.coverage_truncated, "basis": "localized_body_footprint_cell_centers",
            "available": (self.body_bounds_m is not None and robot_pose is not None
                and age is not None and age <= SENSOR_MAX_AGE_NS)}

    def snapshot(self, now, *, scan_ns, odom_ns, tf_ns, active, robot_pose, state):
        self.sequence += 1
        live = state.get("state") in ("STARTING", "RUNNING")
        sensor_ages = {"scan": _age(now, scan_ns), "odometry": _age(now, odom_ns), "tf": _age(now, tf_ns)}
        diagnostics = []
        for value in self.diagnostics.values():
            row = dict(value)
            row["source_age_ns"] = _age(now, row["measurement_monotonic_ns"])
            row["stale"] = not live or row["source_age_ns"] is None or row["source_age_ns"] > 3_000_000_000
            row["observation_scope"] = "LIVE" if live else "TERMINAL"
            diagnostics.append(row)
        self.latest = {"schema": NAV2_OBSERVATION_SCHEMA, "event_type": "nav2_observation",
            "worker_generation": self.generation, "sample_sequence": self.sequence,
            "measurement_monotonic_ns": now, "sample_period_ns": NAV2_SAMPLE_PERIOD_NS,
            "state": state.get("state"), "active": active,
            "observation_scope": "LIVE" if live else "TERMINAL",
            "lifecycle_status": state.get("lifecycle_status"),
            "mission_id": state.get("mission_id"), "selected_goal": state.get("selected_goal"),
            "child_goal_id": state.get("child_goal_id"),
            "transforms": state.get("transform_observation"),
            "goal_lifecycle": {key: state.get(key) for key in (
                "cancellations", "action_active", "cancelling", "frontier_goals", "frontier_rejected")},
            "frontier_startup": state.get("frontier_startup"),
            "following": {"target": state.get("follow_target"),
                "perception": state.get("person_tracking"),
                "last_hold": state.get("last_follow_hold"),
                "dispatches": state.get("following_dispatches", 0),
                "native_feedback_state": state.get("following_state")},
            "bridge_execution": state.get("bridge_execution"),
            "cruise": {key: state.get(key) for key in ("cruise_phase", "coverage_goals", "coverage_reached", "coverage_failed")},
            "maps": {kind: dict(summary, age_ns=_age(now, summary["measurement_monotonic_ns"]))
                     for kind, summary in self.map_summaries.items()},
            "global_costmap_window": self._map_window(robot_pose, pose_ns=tf_ns),
            "local_costmap_window": None if self.local_pose is None else self._map_window(
                self.local_pose[1], "local_costmap", self.local_pose[0]),
            "scan_map_alignment": self._scan_alignment(now),
            "path": self.path,
            "recovery": {"event_count": self.recovery_event_count, "events": list(self.recovery_events),
                         "source_events_truncated": self.recovery_source_events_truncated,
                         "feedback": self.recovery_feedback},
            "sensor_age_ns": sensor_ages,
            "sensor_freshness": {"required": live, "evaluated_monotonic_ns": now,
                "fresh": all(age is not None and age <= SENSOR_MAX_AGE_NS for age in sensor_ages.values())},
            "sensor_measurement_ns": {"scan": scan_ns, "odometry": odom_ns, "tf": tf_ns},
            "controller": self._rate(now), "odometry": self.odometry,
            "callback_latency": self.callback_latency(),
            "mppi_raw_command": self.raw_command, "mppi_raw_command_count": self.raw_command_count,
            "motion_evidence": self.motion_evidence,
            "rc_recovery": state.get("rc_recovery"),
            "goal_geometry": {"rejections": state.get("goal_geometry_rejections"),
                "last_rejection": state.get("goal_geometry_last_rejection"),
                "events": state.get("goal_geometry_rejection_events"),
                "frontier_adjustment": state.get("frontier_goal_adjustment")},
            "measured_stop_count": self.measured_stops, "wall_clearance": self._walls(),
            "coverage": self._coverage(robot_pose, tf_ns, now),
            "navigation_error_count": self.error_count, "navigation_errors": list(self.errors),
            "controller_error_counts": dict(self.controller_error_counts),
            "controller_errors": list(self.controller_errors),
            "diagnostics": diagnostics, "diagnostics_truncated_count": self.diagnostics_truncated,
            "delivery_semantics": "bounded_latest_snapshot"}
        return self.latest


class Nav2Diagnostics(Nav2Telemetry):
    """Use the upstream updater's 1 Hz timer; evidence remains available at 5 Hz."""

    def __init__(self, node, generation, ros_offset_ns, **geometry):
        from diagnostic_updater import Updater
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from rcl_interfaces.msg import Log
        super().__init__(generation, ros_offset_ns, **geometry)
        self._levels = (DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR, DiagnosticStatus.STALE)
        self.subscription = node.create_subscription(DiagnosticArray, "/diagnostics",
            lambda message: self.observe_diagnostics(message, time.monotonic_ns()), 4)
        self.rosout_subscription = node.create_subscription(Log, "/rosout",
            lambda message: self.observe_ros_error(message, time.monotonic_ns()), 32)
        self.updater = Updater(node, period=1.0)
        self.updater.setHardwareID("r2b4_nav2_edge")
        for name in ("components", "controller_frequency", "sensor_tf_freshness", "navigation_errors"):
            self.updater.add(name, lambda stat, kind=name: self._diagnostic(stat, kind))

    def _diagnostic(self, stat, kind):
        row = self.latest
        if row is None:
            stat.summary(self._levels[3], "Waiting for first bridge observation")
            return stat
        now = time.monotonic_ns()
        if kind == "components":
            stat.summary(self._levels[0 if row["state"] == "RUNNING" else 1], str(row["state"]))
            stat.add("active", str(row["active"]))
            stat.add("worker_generation", str(self.generation))
        elif kind == "controller_frequency":
            rate = self._rate(now)
            required = row["active"]
            healthy = (rate["source_hz"] is not None and 16 <= rate["source_hz"] <= 24
                and rate["last_command_age_ns"] is not None and rate["last_command_age_ns"] <= 150_000_000)
            stat.summary(self._levels[0 if healthy or not required else 1],
                "Controller command stream measured" if required else "No active navigation action")
            for key in ("source_hz", "receipt_hz", "source_max_gap_ns", "receipt_max_gap_ns", "last_command_age_ns"):
                stat.add(key, str(rate[key]))
        elif kind == "sensor_tf_freshness":
            ages = {key: _age(now, value) for key, value in row["sensor_measurement_ns"].items()}
            fresh = all(age is not None and age <= SENSOR_MAX_AGE_NS for age in ages.values())
            if row.get("observation_scope") == "TERMINAL":
                stat.summary(self._levels[3], "Inactive bridge; last sensor measurements retained")
            else:
                stat.summary(self._levels[0 if fresh else 1], "Fresh scan, odometry and TF" if fresh else "Missing or stale sensor/TF")
            for key, age in ages.items():
                stat.add(key+"_age_ns", str(age))
        else:
            recent = [error for error in self.errors if 0 <= now-error["measurement_monotonic_ns"] <= 5_000_000_000]
            stat.summary(self._levels[1 if recent else 0], "Recent navigation failure" if recent else "No recent navigation failure")
            stat.add("error_count", str(self.error_count))
            if self.errors:
                stat.add("last_error", self.errors[-1]["message"] or self.errors[-1]["kind"])
        return stat


class Nav2ObservationSampler:
    """Observation-side latest snapshot reader, polling metadata only at 20 Hz."""

    def __init__(self, project_root, *, service="navigation"):
        if service not in {"navigation", "following"}:
            raise ValueError("unsupported navigation observation service")
        self.path = Path(project_root)/"runtime"/("following_server" if service == "following"
                                                else "nav2_planner")/"bridge_status.json"
        self.slam_path = Path(project_root)/"runtime"/"slam_toolbox"/"bridge_status.json"
        self._next_poll_ns = 0
        self._identity = None
        self._previous = None
        self._last_unavailable = None
        self._last_source_ns = None

    def _slam(self, now):
        # Producer -> capture sidecar, without entering the control process.
        try:
            with self.slam_path.open("rb") as stream:
                encoded = stream.read(_MAX_STATUS_BYTES+1)
            if len(encoded) > _MAX_STATUS_BYTES:
                raise ValueError("SLAM_STATUS_EXCEEDS_BOUND")
            state = json.loads(encoded)
            observed = state.get("observed_monotonic_ns")
            fresh = type(observed) is int and 0 <= now-observed <= 1_000_000_000
            return {**{key: state.get(key) for key in (
                "state", "bridge_generation", "observed_monotonic_ns", "error", "scans_received",
                "scans_published", "poses_received", "poses_returned", "superseded",
                "rejected_by_reason", "last_rejection", "last_pose_timing", "last_accepted_pose_timing",
                "last_rejected_pose_timing", "pose_latency_window", "map",
                "map_callback_max_ns", "ingress_drain_max_ns", "ingress_drain_max_packets", "spin_once_max_ns")}, "available": fresh}
        except (OSError, ValueError, TypeError, AttributeError):
            return {"available": False}

    def sample(self, monotonic_ns=None):
        now = time.monotonic_ns() if monotonic_ns is None else monotonic_ns
        if now < self._next_poll_ns:
            return None
        self._next_poll_ns = now+50_000_000
        try:
            info = self.path.stat()
            identity = info.st_ino, info.st_mtime_ns, info.st_size
            if identity == self._identity:
                if self._last_source_ns is not None and now-self._last_source_ns > 1_000_000_000:
                    raise ValueError("NAV2_OBSERVATION_STALE_OR_INVALID")
                return None
            with self.path.open("rb") as stream:
                encoded = stream.read(_MAX_NAV2_STATUS_BYTES+1)
            if len(encoded) > _MAX_NAV2_STATUS_BYTES:
                raise ValueError("NAV2_STATUS_EXCEEDS_BOUND")
            state = json.loads(encoded)
            if not isinstance(state, dict):
                raise ValueError("NAV2_STATUS_INVALID")
            row = state.get("nav2_observation")
            if not isinstance(row, dict) or row.get("schema") != NAV2_OBSERVATION_SCHEMA:
                self._identity = identity
                return None  # Older or planner-only edge has no requested stream.
            source = row.get("measurement_monotonic_ns")
            sequence, generation = row.get("sample_sequence"), row.get("worker_generation")
            if (type(source) is not int or not 0 <= now-source <= 1_000_000_000
                    or type(sequence) is not int or sequence <= 0
                    or type(generation) is not int or generation <= 0):
                raise ValueError("NAV2_OBSERVATION_STALE_OR_INVALID")
            previous = self._previous
            if previous == (generation, sequence):
                self._identity = identity
                return None
            skipped = max(0, sequence-previous[1]-1) if previous and generation == previous[0] else 0
            self._previous = generation, sequence
            self._last_source_ns = source
            self._identity = identity
            row = dict(row, observer_received_monotonic_ns=now, snapshots_superseded=skipped,
                available=True, recovered_after_unavailable=self._last_unavailable is not None,
                slam=self._slam(now))
            self._last_unavailable = None
            return row
        except FileNotFoundError:
            return None
        except (OSError, ValueError, TypeError, RecursionError) as exc:
            reason = str(exc)[:128]
            if self._last_unavailable == reason:
                return None
            self._last_unavailable = reason
            return {"schema": NAV2_OBSERVATION_SCHEMA, "event_type": "nav2_observation_unavailable",
                "measurement_monotonic_ns": now, "reason": reason, "available": False}
