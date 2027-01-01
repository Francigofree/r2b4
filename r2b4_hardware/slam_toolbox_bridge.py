"""ROS-only SLAM Toolbox edge. Imported by its isolated interpreter, never L0–L12.

Scan bytes arrive directly from the LiDAR owner. Only correlated, scan-time
base poses return to that owner; global map geometry stays in this process.
"""
from __future__ import annotations

import argparse
from collections import OrderedDict, deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import socket
import sys
import time
import uuid

from r2b4_hardware.slam_toolbox_transport import (
    MAX_PACKET_BYTES, SlamOdometryPacket, SlamScanPacket, SlamPosePacket,
    decode_packet, encode_pose,
)
from r2b4_orchestration.status_writer import Nav2StatusWriter
from r2b4_perception.odometry_protocol import (
    PERSON_ODOMETRY_TOPIC, PersonOdometry, encode_person_odometry,
)

MAP_FRAME = "R2B4_BOOT_ROBOT_MAP"
ODOM_FRAME = "R2B4_ODOM_LOCAL"
BASE_FRAME = "base_link"
LASER_FRAME = "r2b4_laser"
MAX_SOURCE_AGE_NS = 250_000_000
MAX_ODOM_BRACKET_NS = 100_000_000


def person_odometry(packet: SlamOdometryPacket, bridge_generation: int) -> PersonOdometry:
    """The actual accepted producer pose and its epoch, in one immutable value."""
    if not isinstance(packet, SlamOdometryPacket) or not (
            packet.local_translation_valid and packet.heading_valid):
        raise ValueError("person odometry requires a qualified original pose")
    return PersonOdometry(bridge_generation, packet.session_id, packet.source_pid,
        packet.generation, packet.tick_id, packet.monotonic_ns,
        packet.x_m, packet.y_m, packet.yaw_rad)


def pose_measurement_is_fresh(measurement_ns, observed_ns, maximum_age_ns):
    """Global-fix admission uses the original scan midpoint, never receipt."""
    return 0 <= observed_ns - measurement_ns <= maximum_age_ns


def pose_latency(scan, received_ns, published_ns, callback_ns, info, ros_offset_ns, *, callback_wall_ns=None):
    """Passive stage times; DDS timestamps never replace scan measurement time."""
    def dds_time(name):
        stamp = info.get(name, 0) if isinstance(info, dict) else getattr(info, name, 0)
        # Compare DDS epoch stamps with the callback's epoch clock, then map
        # the duration to monotonic. An NTP correction since startup must not
        # masquerade as executor queue time.
        offset = ros_offset_ns if callback_wall_ns is None else callback_wall_ns-callback_ns
        value = stamp - offset
        return value if stamp > 0 and published_ns <= value <= callback_ns else None

    sent, delivered = dds_time("source_timestamp"), dds_time("received_timestamp")
    return {"source_sequence": scan.source_sequence, "measurement_ns": scan.measurement_ns,
        "scan_received_ns": received_ns, "scan_published_ns": published_ns,
        "pose_sent_ns": sent, "pose_dds_received_ns": delivered, "pose_callback_ns": callback_ns,
        "dds_timestamp_valid": sent is not None and delivered is not None and sent <= delivered,
        "measurement_to_ingress_ns": received_ns-scan.measurement_ns,
        "ingress_to_scan_publish_ns": published_ns-received_ns,
        "scan_publish_to_callback_ns": callback_ns-published_ns,
        "scan_publish_to_pose_send_ns": None if sent is None else sent-published_ns,
        "dds_transport_ns": None if sent is None or delivered is None or delivered < sent else delivered-sent,
        "callback_queue_ns": None if delivered is None else callback_ns-delivered,
        "measurement_to_acceptance_ns": callback_ns-scan.measurement_ns}


def pose_latency_window(rows):
    """Bounded rolling evidence including rejected poses, not only survivors."""
    result = {"sample_count": len(rows), "capacity": 64}
    for name in ("measurement_to_ingress_ns", "ingress_to_scan_publish_ns",
                 "scan_publish_to_callback_ns", "scan_publish_to_pose_send_ns", "dds_transport_ns", "callback_queue_ns",
                 "measurement_to_acceptance_ns"):
        values = sorted(row[name] for row in rows if row[name] is not None)
        result[name] = {"count": len(values), "p50": values[(len(values)-1)//2] if values else None,
            "p95": values[math.ceil(.95*len(values))-1] if values else None,
            "max": max(values, default=None)}
    return result


@dataclass(frozen=True, slots=True)
class ScanPose:
    generation: int
    x_m: float
    y_m: float
    yaw_rad: float


def odometry_twist(previous: SlamOdometryPacket | None, current: SlamOdometryPacket):
    """Body twist from qualified same-generation measurements, never receipt time."""
    if (previous is None or previous.session_id != current.session_id
            or previous.generation != current.generation
            or not all((previous.local_translation_valid, previous.heading_valid,
                        current.local_translation_valid, current.heading_valid))):
        return None
    elapsed = current.monotonic_ns-previous.monotonic_ns
    if not 0 < elapsed <= MAX_ODOM_BRACKET_NS:
        return None
    dt = elapsed/1e9
    yaw_delta = math.atan2(math.sin(current.yaw_rad-previous.yaw_rad),
                          math.cos(current.yaw_rad-previous.yaw_rad))
    middle_yaw = previous.yaw_rad+yaw_delta/2
    velocity = ((current.x_m-previous.x_m)*math.cos(middle_yaw)
                +(current.y_m-previous.y_m)*math.sin(middle_yaw))/dt
    return velocity, yaw_delta/dt


def ros_scan_ranges(scan: SlamScanPacket) -> list[float]:
    """Keep missing wire bins out of Karto's unfiltered scan matcher.

    Zero is the compact transport's missing-return sentinel. Karto's matcher
    does not apply LaserScan.range_min to its lookup points, so forwarding zero
    would create repeated points at the laser origin. NaN is explicitly ignored
    by both its matching and occupancy paths.
    """
    return [value if value != 0.0 else math.nan for value in scan.ranges_m]


def align_scan(scan: SlamScanPacket, history) -> ScanPose | None:
    """Interpolate qualified local odometry; never extrapolate across a reset."""
    previous = None
    for current in history:
        if current.session_id != scan.session_id:
            continue
        if current.monotonic_ns == scan.measurement_ns:
            if current.local_translation_valid and current.heading_valid:
                return ScanPose(current.generation, current.x_m, current.y_m, current.yaw_rad)
            return None
        if current.monotonic_ns > scan.measurement_ns:
            if (previous is None or previous.generation != current.generation
                    or not all((previous.local_translation_valid, previous.heading_valid,
                                current.local_translation_valid, current.heading_valid))
                    or current.monotonic_ns - previous.monotonic_ns > MAX_ODOM_BRACKET_NS):
                return None
            fraction = ((scan.measurement_ns - previous.monotonic_ns)
                        / (current.monotonic_ns - previous.monotonic_ns))
            delta = math.atan2(math.sin(current.yaw_rad - previous.yaw_rad),
                               math.cos(current.yaw_rad - previous.yaw_rad))
            yaw = previous.yaw_rad + fraction * delta
            return ScanPose(current.generation,
                previous.x_m + fraction * (current.x_m - previous.x_m),
                previous.y_m + fraction * (current.y_m - previous.y_m),
                math.atan2(math.sin(yaw), math.cos(yaw)))
        previous = current
    return None


def conservative_covariance(covariance) -> tuple[float, float, float]:
    """Validate planar ROS covariance and bound its full correlated matrix.

    Positive diagonal scaling produces a unit-diagonal correlation matrix,
    making the symmetry/minor tolerances independent of variance magnitude.
    Absolute row sums provide a diagonal upper bound in the PSD ordering;
    dropping cross-covariances would not provide that guarantee.
    """
    try:
        if len(covariance) != 36:
            raise ValueError("SLAM covariance must contain 36 ROS entries")
        planar = tuple(float(covariance[index]) for index in (0, 1, 5, 6, 7, 11, 30, 31, 35))
    except (TypeError, IndexError, OverflowError) as exc:
        raise ValueError("SLAM covariance must contain finite numeric entries") from exc
    if any(not math.isfinite(value) for value in planar):
        raise ValueError("SLAM planar covariance must be finite")
    diagonal = planar[0], planar[4], planar[8]
    if min(diagonal) <= 0:
        raise ValueError("SLAM covariance diagonal must be positive")
    roots = tuple(math.sqrt(value) for value in diagonal)
    correlations = []
    envelopes = []
    for row, column in ((0, 1), (0, 2), (1, 2)):
        forward, reverse = planar[3*row+column], planar[3*column+row]
        large, small = max(roots[row], roots[column]), min(roots[row], roots[column])
        normalized_forward, normalized_reverse = (forward / large) / small, (reverse / large) / small
        if (not math.isfinite(normalized_forward) or not math.isfinite(normalized_reverse)
                or abs(normalized_forward-normalized_reverse)
                > 1e-7 * max(1., abs(normalized_forward), abs(normalized_reverse))):
            raise ValueError("SLAM covariance must be symmetric")
        correlation = (normalized_forward + normalized_reverse) / 2
        if not math.isfinite(correlation) or 1 - correlation*correlation < -1e-10:
            raise ValueError("SLAM covariance has a negative principal minor")
        correlations.append(correlation)
        envelopes.append(max(abs(forward), abs(reverse)))
    xy, xyaw, yyaw = correlations
    determinant = 1 + 2*xy*xyaw*yyaw - xy*xy - xyaw*xyaw - yyaw*yyaw
    if determinant < -1e-10:
        raise ValueError("SLAM covariance is not positive semidefinite")
    exy, exyaw, eyyaw = envelopes
    try:
        rows = ((diagonal[0], exy, exyaw), (diagonal[1], exy, eyyaw),
                (diagonal[2], exyaw, eyyaw))
        # A correctly rounded sum can still round downward. With strongly
        # unequal scales that could erase a cross-term from the upper bound.
        bounded = tuple(math.nextafter(math.fsum(row), math.inf) if any(row[1:]) else row[0]
                        for row in rows)
    except OverflowError as exc:
        raise ValueError("SLAM covariance bound overflow") from exc
    if any(not math.isfinite(value) for value in bounded):
        raise ValueError("SLAM covariance bound must be finite")
    return bounded


def publish_status(writer, state):
    # Reuse the existing bounded observation writer. Its input is immutable
    # JSON; no ROS object, pose callback or localization authority crosses it.
    snapshot = dict(state, status_writer=writer.snapshot())
    measured = state.get("last_pose_measurement_ns")
    snapshot["localized"] = (state.get("state") == "ACTIVE" and state.get("map_messages", 0) > 0
        and type(measured) is int and pose_measurement_is_fresh(
            measured, time.monotonic_ns(), state["maximum_pose_age_ns"]))
    writer.publish(json.dumps(snapshot, sort_keys=True, allow_nan=False) + "\n")


def run(args) -> int:
    # ROS and its numpy/transport dependencies exist exclusively in this edge.
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.node import Node
    from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import OccupancyGrid, Odometry
    from std_msgs.msg import String
    from lifecycle_msgs.srv import ChangeState
    from slam_toolbox.srv import DeserializePoseGraph
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

    restored = None
    if args.restore_map:
        from tools.slam_toolbox import read_map
        restored = read_map(Path(args.restore_map))
        if args.initial_pose is None or args.map_id != restored["map_id"]:
            raise ValueError("restored map requires matching identity and an explicit initial pose")
    elif args.slam_mode == "localization":
        raise ValueError("localization requires a verified native map")
    path = Path(args.socket)
    status_path = Path(args.status_path)
    status_path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        raise RuntimeError(f"SLAM socket is already owned: {path}")
    ingress = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    ingress.setblocking(False)
    ingress.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 64 * MAX_PACKET_BYTES)
    ingress.bind(str(path))
    os.chmod(path, 0o600)
    bridge_generation = time.monotonic_ns()
    # One reversible clock-domain translation. Receipt time never substitutes
    # for measurement time; both the original ns and offset are observable.
    ros_offset_ns = time.time_ns() - time.monotonic_ns()
    state = {"state": "STARTING", "pid": os.getpid(),
             "bridge_generation": bridge_generation, "ros_offset_ns": ros_offset_ns,
             "scans_received": 0, "scans_published": 0, "poses_received": 0,
             "poses_returned": 0, "rejected": 0, "superseded": 0,
             "rejected_by_reason": {}, "last_rejection": None,
             "map_messages": 0, "map_frame": MAP_FRAME,
             "max_scan_age_ns": 0, "max_pose_age_ns": 0,
             "maximum_pose_age_ns": args.maximum_pose_age_ns,
             "map_id": args.map_id or "slam:" + uuid.uuid4().hex,
             "map_revision": restored["map_revision"] if restored else None,
             "slam_mode": args.slam_mode,
             "restore_state": "PENDING" if restored else "NEW_MAP",
             "session_id": None, "generation": None, "error": None}
    stopped = False

    def stop(_number, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    class SlamBridgeNode(Node):
        # Fixed ROS endpoints need no default log-only QoS/type event handlers
        # in every wait set. Explicit event callbacks remain supported; source
        # freshness, lifecycle and transport failure checks are unchanged.
        def create_publisher(self, *values, **options):
            options.setdefault("event_callbacks", PublisherEventCallbacks(use_default_callbacks=False))
            return super().create_publisher(*values, **options)

        def create_subscription(self, *values, **options):
            options.setdefault("event_callbacks", SubscriptionEventCallbacks(use_default_callbacks=False))
            return super().create_subscription(*values, **options)

    node = SlamBridgeNode("r2b4_slam_bridge", start_parameter_services=False)
    global_localizer = None
    if args.global_localization:
        if restored is None or args.slam_mode != "localization":
            raise ValueError("global localization requires a saved localization map")
        from .global_relocalization import NativeGlobalRelocalizer
        global_localizer = NativeGlobalRelocalizer(node, Path(args.project_root).resolve(),
            args.restore_map, restored, ros_offset_ns)
    initial_pose_publisher = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    broadcaster = TransformBroadcaster(node)
    static_broadcaster = StaticTransformBroadcaster(node)
    publisher = node.create_publisher(LaserScan, "/r2b4/slam/scan", 1)
    odometry_publisher = node.create_publisher(Odometry, "/r2b4/odom", 1)
    person_odometry_publisher = node.create_publisher(String, PERSON_ODOMETRY_TOPIC,
        QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT))
    change_state = node.create_client(ChangeState, "/slam_toolbox/change_state")
    deserialize = node.create_client(DeserializePoseGraph, "/slam_toolbox/deserialize_map") if restored else None
    restore_future = None
    map_ready = restored is None
    lifecycle_future = None
    lifecycle_transition = 1  # CONFIGURE then ACTIVATE (3)
    lifecycle_active = False
    history = deque(maxlen=128)
    associations = OrderedDict()
    pose_timings = deque(maxlen=64)
    pending = None
    geometry = None
    last_sequence = 0
    last_status_ns = 0
    last_localized = None

    def stamp(message, monotonic_ns):
        ros_ns = monotonic_ns + ros_offset_ns
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(ros_ns, 1_000_000_000)

    def reject(reason):
        state["rejected"] += 1
        counts = state["rejected_by_reason"]
        counts[reason] = counts.get(reason, 0) + 1
        state["last_rejection"] = reason

    def pose_callback(message, info):
        nonlocal last_localized
        state["poses_received"] += 1
        ros_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        context = associations.pop(ros_ns, None)
        if context is None:
            reject("POSE_SCAN_ASSOCIATION_MISSING")
            return
        if message.header.frame_id != MAP_FRAME:
            reject("POSE_FRAME_MISMATCH")
            return
        scan, aligned, address, received_ns, published_ns = context
        callback_ns = time.monotonic_ns()
        timing = pose_latency(scan, received_ns, published_ns, callback_ns, info, ros_offset_ns,
                              callback_wall_ns=time.time_ns())
        state["last_pose_timing"] = timing
        pose_timings.append(timing)
        age = callback_ns - scan.measurement_ns
        q = message.pose.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not pose_measurement_is_fresh(scan.measurement_ns, callback_ns, args.maximum_pose_age_ns):
            timing["outcome"] = "POSE_MEASUREMENT_STALE"
            state["last_rejected_pose_timing"] = timing
            reject("POSE_MEASUREMENT_STALE")
            return
        if (not address or not math.isfinite(norm) or abs(norm - 1.0) > 0.01
                or abs(q.x) > 0.01 or abs(q.y) > 0.01):
            reject("POSE_ORIENTATION_OR_REPLY_INVALID")
            return
        p = message.pose.pose.position
        c = message.pose.covariance
        try:
            variance_x, variance_y, variance_yaw = conservative_covariance(c)
        except ValueError:
            reject("POSE_COVARIANCE_INVALID")
            return
        try:
            # SLAM Toolbox publishes Karto GetCorrectedPose, the robot base
            # pose; the laser extrinsics have already been applied by Karto.
            result = SlamPosePacket(scan.session_id, scan.source_sequence,
                scan.measurement_ns, aligned.generation, p.x, p.y,
                math.atan2(2*q.w*q.z, 1 - 2*q.z*q.z), variance_x, variance_y, variance_yaw,
                bridge_generation)
            if global_localizer is not None and not global_localizer.admit_slam(
                    (p.x, p.y, result.yaw_rad), scan.measurement_ns):
                reject("GLOBAL_LOCALIZATION_PENDING")
                return
            ingress.sendto(encode_pose(result), address)
        except ValueError:
            reject("POSE_VALUE_INVALID")
            return
        except OSError:
            reject("POSE_REPLY_TRANSPORT_FAILED")
            return
        state["poses_returned"] += 1
        timing["pose_return_ns"] = time.monotonic_ns()
        timing["callback_to_return_ns"] = timing["pose_return_ns"]-callback_ns
        timing["outcome"] = "ACCEPTED"
        state["last_accepted_pose_timing"] = timing
        state["last_pose_measurement_ns"] = scan.measurement_ns
        state["last_pose_sequence"] = scan.source_sequence
        state["last_pose"] = [p.x, p.y, result.yaw_rad]
        last_localized = ((p.x, p.y, result.yaw_rad), aligned)
        state["last_pose_covariance"] = [variance_x, variance_y, variance_yaw]
        state["last_pose_source_covariance"] = [float(c[index]) for index in (0, 1, 5, 6, 7, 11, 30, 31, 35)]
        state["max_pose_age_ns"] = max(state["max_pose_age_ns"], age)

    def map_callback(message):
        started_ns = time.monotonic_ns()
        cells = message.info.width * message.info.height
        if (message.header.frame_id != MAP_FRAME or cells <= 0 or cells != len(message.data)
                or cells > args.max_map_cells):
            state["error"] = "MAP_RESOURCE_OR_FRAME_LIMIT"
            return
        state["map_messages"] += 1
        state["map"] = {"width": message.info.width, "height": message.info.height,
                        "resolution_m": message.info.resolution, "cells": cells,
                        "observed_cells": sum(v >= 0 for v in message.data)}
        state["map_callback_max_ns"] = max(state.get("map_callback_max_ns", 0),
                                            time.monotonic_ns()-started_ns)

    # Poses superseded before callback dispatch cannot become fresher by
    # waiting in a ten-message DDS history. Keep the newest physical fix.
    node.create_subscription(PoseWithCovarianceStamped, "/pose", pose_callback, 1)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, "/map", map_callback, map_qos)
    status_writer = Nav2StatusWriter(status_path, file_mode=0o600)
    # Register once: the rclpy convenience wrapper adds/removes the node and
    # triggers the executor guard on every poll, rebuilding an unchanged set.
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while not stopped and rclpy.ok():
            now = time.monotonic_ns()
            if now - bridge_generation > args.max_duration_s * 1_000_000_000:
                raise RuntimeError("SLAM_SESSION_DURATION_LIMIT")
            if state["error"]:
                raise RuntimeError(state["error"])
            if global_localizer is not None:
                global_localizer.poll(now)
                if global_localizer.stage == "SEED_READY":
                    initial = PoseWithCovarianceStamped()
                    stamp(initial, now)
                    initial.header.frame_id = MAP_FRAME
                    x, y, yaw = global_localizer.seed
                    initial.pose.pose.position.x, initial.pose.pose.position.y = x, y
                    initial.pose.pose.orientation.z = math.sin(yaw/2)
                    initial.pose.pose.orientation.w = math.cos(yaw/2)
                    initial_pose_publisher.publish(initial)
                    global_localizer.seeded(now)
                state["global_localization"] = global_localizer.snapshot()
            if not lifecycle_active:
                if lifecycle_future is not None and lifecycle_future.done():
                    if not lifecycle_future.result().success:
                        raise RuntimeError("SLAM_LIFECYCLE_TRANSITION_FAILED")
                    lifecycle_future = None
                    if lifecycle_transition == 3:
                        lifecycle_active = True
                        state["state"] = "ACTIVE"
                    else:
                        lifecycle_transition = 3
                if not lifecycle_active and lifecycle_future is None and change_state.service_is_ready():
                    request = ChangeState.Request()
                    request.transition.id = lifecycle_transition
                    lifecycle_future = change_state.call_async(request)
                if now - bridge_generation > 20_000_000_000:
                    raise RuntimeError("SLAM_LIFECYCLE_STARTUP_TIMEOUT")
            if lifecycle_active and not map_ready:
                # Jazzy's DeserializePoseGraph has an empty response, including
                # on some read failures. Require an actual nonempty map before
                # publishing any scans; a failed resume cannot build a new map
                # under the saved identity.
                if restore_future is None and deserialize.service_is_ready():
                    request = DeserializePoseGraph.Request()
                    request.filename = args.restore_map
                    request.match_type = (request.LOCALIZE_AT_POSE if args.slam_mode == "localization"
                                          else request.START_AT_GIVEN_POSE)
                    request.initial_pose.x, request.initial_pose.y, request.initial_pose.theta = args.initial_pose
                    restore_future = deserialize.call_async(request)
                    state["restore_state"] = "DESERIALIZING"
                if restore_future is not None and restore_future.done():
                    if restore_future.exception() is not None:
                        raise RuntimeError("SLAM_DESERIALIZE_FAILED")
                    if state["map_messages"] > 0:
                        map_ready = True
                        state["restore_state"] = "LOADED"
                if now - bridge_generation > 20_000_000_000:
                    raise RuntimeError("SLAM_RESTORE_MAP_TIMEOUT")
            drain_started_ns = time.monotonic_ns()
            drained = 0
            for _ in range(64):
                try:
                    data, address = ingress.recvfrom(MAX_PACKET_BYTES + 1)
                except BlockingIOError:
                    break
                drained += 1
                try:
                    packet = decode_packet(data)
                except ValueError:
                    reject("INGRESS_PACKET_INVALID")
                    continue
                if not isinstance(packet, (SlamScanPacket, SlamOdometryPacket)):
                    reject("INGRESS_PACKET_KIND_INVALID")
                    continue
                if state["session_id"] is None:
                    state["session_id"] = packet.session_id
                elif state["session_id"] != packet.session_id:
                    raise RuntimeError("ROBOT_SESSION_CHANGED_RESTART_SLAM")
                if isinstance(packet, SlamOdometryPacket):
                    state["odometry_source_pid"] = packet.source_pid
                    if state["generation"] is None:
                        state["generation"] = packet.generation
                    elif state["generation"] != packet.generation:
                        raise RuntimeError("ODOMETRY_GENERATION_CHANGED_RESTART_SLAM")
                    if 0 <= time.monotonic_ns() - packet.monotonic_ns <= 2_000_000_000:
                        if not history or packet.monotonic_ns > history[-1].monotonic_ns:
                            previous = history[-1] if history else None
                            history.append(packet)
                            if packet.local_translation_valid and packet.heading_valid:
                                # Original pose and provenance travel atomically;
                                # consumers never join a standard pose to mutable status.
                                person_odometry_publisher.publish(String(data=encode_person_odometry(
                                    person_odometry(packet, bridge_generation))))
                                transform = TransformStamped()
                                stamp(transform, packet.monotonic_ns)
                                transform.header.frame_id, transform.child_frame_id = ODOM_FRAME, BASE_FRAME
                                transform.transform.translation.x, transform.transform.translation.y = packet.x_m, packet.y_m
                                transform.transform.rotation.z = math.sin(packet.yaw_rad/2)
                                transform.transform.rotation.w = math.cos(packet.yaw_rad/2)
                                broadcaster.sendTransform(transform)
                                twist = odometry_twist(previous, packet)
                                if twist is not None:
                                    odometry = Odometry()
                                    stamp(odometry, packet.monotonic_ns)
                                    odometry.header.frame_id, odometry.child_frame_id = ODOM_FRAME, BASE_FRAME
                                    odometry.pose.pose.position.x, odometry.pose.pose.position.y = packet.x_m, packet.y_m
                                    odometry.pose.pose.orientation = transform.transform.rotation
                                    odometry.twist.twist.linear.x, odometry.twist.twist.angular.z = twist
                                    odometry_publisher.publish(odometry)
                                    state["last_odometry_measurement_ns"] = packet.monotonic_ns
                else:
                    state["scans_received"] += 1
                    if packet.source_sequence > last_sequence:
                        if pending is not None:
                            state["superseded"] += 1
                        pending = packet, address, time.monotonic_ns()
                        last_sequence = packet.source_sequence
            state["ingress_drain_max_ns"] = max(state.get("ingress_drain_max_ns", 0),
                                                time.monotonic_ns()-drain_started_ns)
            state["ingress_drain_max_packets"] = max(state.get("ingress_drain_max_packets", 0), drained)
            if pending is not None and lifecycle_active and map_ready:
                scan, address, received_ns = pending
                age = time.monotonic_ns() - scan.measurement_ns
                aligned = align_scan(scan, history)
                if age < 0 or age > MAX_SOURCE_AGE_NS:
                    reject("SCAN_MEASUREMENT_STALE_OR_POSE_UNALIGNED")
                    pending = None
                elif aligned is not None:
                    new_geometry = (len(scan.ranges_m), scan.minimum_range_m,
                        scan.maximum_range_m, scan.lidar_x_m, scan.lidar_y_m)
                    if geometry is not None and geometry != new_geometry:
                        raise RuntimeError("LIDAR_GEOMETRY_CHANGED_RESTART_SLAM")
                    if geometry is None:
                        geometry = new_geometry
                        transform = TransformStamped()
                        stamp(transform, scan.measurement_ns)
                        transform.header.frame_id = BASE_FRAME
                        transform.child_frame_id = LASER_FRAME
                        transform.transform.translation.x = scan.lidar_x_m
                        transform.transform.translation.y = scan.lidar_y_m
                        transform.transform.rotation.w = 1.0
                        static_broadcaster.sendTransform(transform)
                    message = LaserScan()
                    stamp(message, scan.measurement_ns)
                    message.header.frame_id = LASER_FRAME
                    message.angle_min = 0.0
                    message.angle_increment = 2 * math.pi / len(scan.ranges_m)
                    message.angle_max = (len(scan.ranges_m) - 1) * message.angle_increment
                    message.range_min = scan.minimum_range_m
                    message.range_max = scan.maximum_range_m
                    message.scan_time = (scan.scan_end_ns - scan.scan_start_ns) / 1e9
                    # Producer motion compensation, when available, already
                    # expresses returns at the canonical midpoint. Angular
                    # rebinning has no per-ray ordering to expose to ROS.
                    message.time_increment = 0.0
                    message.ranges = ros_scan_ranges(scan)
                    ros_ns = scan.measurement_ns + ros_offset_ns
                    published_ns = time.monotonic_ns()
                    associations[ros_ns] = scan, aligned, address, received_ns, published_ns
                    while len(associations) > 32:
                        associations.popitem(last=False)
                    if global_localizer is not None:
                        global_localizer.observe_scan(scan, aligned, last_localized)
                    publisher.publish(message)
                    state["scans_published"] += 1
                    state["last_scan_measurement_ns"] = scan.measurement_ns
                    state["last_scan_sequence"] = scan.source_sequence
                    state["max_scan_age_ns"] = max(state["max_scan_age_ns"], age)
                    pending = None
                    if state["scans_published"] >= args.max_scans:
                        raise RuntimeError("SLAM_SESSION_SCAN_LIMIT_SAVE_AND_RESTART")
            spin_started_ns = time.monotonic_ns()
            executor.spin_once(timeout_sec=0.005)
            state["spin_once_max_ns"] = max(state.get("spin_once_max_ns", 0),
                                            time.monotonic_ns()-spin_started_ns)
            if now - last_status_ns >= 200_000_000:
                state["pose_latency_window"] = pose_latency_window(pose_timings)
                state["observed_monotonic_ns"] = now
                publish_status(status_writer, state)
                last_status_ns = now
        state["state"] = "STOPPED"
        return 0
    except Exception as exc:
        state["state"] = "FAILED"
        state["error"] = f"{type(exc).__name__}:{exc}"
        raise
    finally:
        try:
            publish_status(status_writer, state)
            if not status_writer.close():
                print("SLAM status writer shutdown deadline exceeded", file=sys.stderr, flush=True)
        finally:
            if global_localizer is not None:
                global_localizer.close()
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown()
            ingress.close()
            path.unlink(missing_ok=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True)
    parser.add_argument("--status-path", required=True)
    parser.add_argument("--project-root", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--maximum-pose-age-ns", type=int, required=True)
    parser.add_argument("--max-duration-s", type=int, default=7200)
    parser.add_argument("--max-scans", type=int, default=30000)
    parser.add_argument("--max-map-cells", type=int, default=1_000_000)
    parser.add_argument("--map-id")
    parser.add_argument("--slam-mode", choices=("mapping", "localization"), default="mapping")
    parser.add_argument("--restore-map")
    parser.add_argument("--initial-pose", nargs=3, type=float)
    parser.add_argument("--global-localization", action="store_true")
    args = parser.parse_args(argv)
    if min(args.max_duration_s, args.max_scans, args.max_map_cells, args.maximum_pose_age_ns) <= 0:
        parser.error("resource budgets must be positive")
    if args.initial_pose is not None and any(not math.isfinite(v) for v in args.initial_pose):
        parser.error("initial pose must be finite")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
