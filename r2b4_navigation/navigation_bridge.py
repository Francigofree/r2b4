"""ROS-only full Nav2 edge. No command gateway, GPIO or motor capability."""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import socket
import time

from r2b4_navigation.transport import (
    COMMAND_TTL_NS, HEARTBEAT_MAX_AGE_NS, MAX_PACKET_BYTES, SENSOR_MAX_AGE_NS,
    decode_packet, encode_packet,
)
from r2b4_motion.contracts import GLOBAL_FRAME_ID, LOCAL_FRAME_ID
from r2b4_navigation.recovery import spin_velocity
from r2b4_navigation.diagnostics import NAV2_SAMPLE_PERIOD_NS, Nav2Diagnostics, Nav2StatusWriter
from r2b4_orchestration.following_protocol import decode_following_command
from r2b4_perception.following_perception import FollowingPerception
from r2b4_navigation.service_readiness import READINESS_OPERATION, send_readiness
from r2b4_perception.face_person import FacePersonPolicy
from r2b4_perception.person_protocol import PersonConsumers, PERSON_OPERATIONS
from r2b4_perception.odometry_protocol import PERSON_ODOMETRY_TOPIC
from r2b4_orchestration.vision_client import VisionClient

_REQUEST_IDENTITY = ("mission_id", "goal_id", "odom_generation", "mode", "goal",
                     "goal_tolerance_m", "yaw_tolerance_rad", "max_v_mps", "max_omega_rad_s")


def require_sensor_time(measured):
    """An original scan/odometry stamp must map into this host boot's time."""
    if measured <= 0:
        # A negative host-monotonic sample cannot come from this boot. Do not
        # hide a source clock mismatch behind repeated ordinary stale HOLDs.
        raise ValueError("NAV2_SENSOR_CLOCK_DOMAIN_INVALID")


def reply_person_observation(channel, packet, address, consumers, now_ns):
    """A departed observation peer cannot take down other consumers or navigation."""
    try:
        person = consumers.request(packet, now_ns)
        key = "objects" if packet["operation"].startswith("OBJECT_") else "person"
        output = {"request_id": packet.get("request_id"), key: person}
    except (ValueError, RuntimeError) as exc:
        output = {"request_id": packet.get("request_id"), "error": str(exc)[:256]}
    try:
        channel.sendto(encode_packet(output), address)
        return True
    except OSError:
        return False


@dataclass
class NativeVelocityOrder:
    """One order across motion, stand-off and hard-zero native output ports."""
    last: tuple[int, int] = (-1, -1)
    revoked_following_action: int | None = None

    def newer(self, stamp, *, zero, standoff, action, following):
        order = (stamp, 2 if zero and not standoff else 1 if standoff else 0)
        return (order > self.last
            and not (following and self.revoked_following_action == action))

    def accept(self, stamp, *, zero, standoff, action, following):
        if not self.newer(stamp, zero=zero, standoff=standoff, action=action, following=following):
            return False
        self.last = (stamp, 2 if zero and not standoff else 1 if standoff else 0)
        if following and zero and not standoff:
            self.revoked_following_action = action
        return True


@dataclass
class FollowingEvidenceFence:
    """A held measurement cannot regain authority when a newer target returns."""
    invalidated_through_ns: int = -1

    def hold(self, measurement_ns):
        if measurement_ns is not None:
            self.invalidated_through_ns = max(self.invalidated_through_ns, measurement_ns)

    def permits(self, measurement_ns):
        return measurement_ns > self.invalidated_through_ns


def same_navigation_session(left, right):
    following = left["mode"] == right["mode"] and left["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"}
    return (all(left[key] == right[key] for key in _REQUEST_IDENTITY
                if not following or key != "goal")
            and (not following or all(left.get(key) == right.get(key) for key in (
                "target_id", "odom_source_session_id", "odom_source_pid"))))


@dataclass
class NavigationSensorHold:
    """Bounded cancellation of an action whose physical sensors went stale.

    This retains only the same mission's goal. A completed Following TF_ERROR
    uses the same bounded hold as an observed sensor interruption. Other action
    failures remain terminal. No velocity is renewed and a changed request
    identity discards the hold. A new action needs completed cancellation/result
    and post-hold physical evidence plus a live heartbeat.
    """
    episodes: int = 0
    barrier_ns: int = 0
    deadline_ns: int = 0
    active: bool = False
    exhausted: bool = False
    resumes: int = 0

    def begin(self, now_ns):
        if self.active or self.exhausted:
            return
        self.episodes += 1
        self.barrier_ns = now_ns
        self.deadline_ns = now_ns + 3_000_000_000
        self.active = True
        self.exhausted = self.episodes > 3

    def revalidate(self, now_ns, heartbeat_ns, sensors, *, fresh, action_pending):
        if not self.active or self.exhausted:
            return
        if now_ns >= self.deadline_ns:
            self.exhausted = True
        elif (fresh and not action_pending and self.barrier_ns < heartbeat_ns <= now_ns
                and all(self.barrier_ns < stamp <= now_ns for stamp in sensors)):
            self.active = False
            self.resumes += 1

    def snapshot(self):
        return dict(episodes=self.episodes, barrier_ns=self.barrier_ns,
            deadline_ns=self.deadline_ns, active=self.active,
            exhausted=self.exhausted, resumes=self.resumes)


def following_failure_status(hold, now_ns, *, result_status, error_code, tf_error_code):
    """Only a completed native TF abort may enter sensor revalidation.

    The native completed-pose guard can observe a TF gap before the bridge's
    sensor age limit. Its hard zero still revokes that action; this does not
    resume it or change the locked person. The next action must cross the
    existing post-hold evidence barrier, within the original mission's budget.
    """
    # ROS action_msgs/GoalStatus.STATUS_ABORTED is 6. A cancelled action is not
    # a retry request, even if its result happens to contain a TF error code.
    if result_status != 6 or error_code != tf_error_code:
        return "FAILED"
    hold.begin(now_ns)
    return "FAILED" if hold.exhausted else "STALE"


def velocity_request(history, current, produced_ns, *, target_measurement_ns=None):
    """Bind a completed command to a request that existed at production.

    A newer heartbeat for the same mission can arrive before the ROS command
    callback. It must neither invalidate that command nor acquire its lineage.
    """
    if current is None:
        return None
    return next((item for item in reversed(history)
        if item[0]["source_ns"] <= produced_ns
        and (target_measurement_ns is None or item[0].get("target_measurement_ns") == target_measurement_ns)
        and same_navigation_session(item[0], current[0])), None)


def validate_request(packet, now_ns):
    for key in ("mission_id", "goal_id"):
        if not isinstance(packet.get(key), str) or not 0 < len(packet[key]) <= 256:
            raise ValueError("invalid navigation identity")
    if packet.get("operation") == "CANCEL":
        return
    expected_frame = LOCAL_FRAME_ID if packet.get("mode") in {"FOLLOW_PERSON", "FACE_PERSON"} else GLOBAL_FRAME_ID
    if packet.get("operation") != "NAVIGATE" or packet.get("frame_id") != expected_frame:
        raise ValueError("invalid navigation operation/frame")
    for key in ("source_ns", "source_tick_id", "odom_generation", "transform_revision"):
        if type(packet.get(key)) is not int or packet[key] < 0:
            raise ValueError("invalid navigation lineage")
    if not 0 <= now_ns-packet["source_ns"] <= HEARTBEAT_MAX_AGE_NS:
        raise ValueError("navigation heartbeat expired")
    for key, maximum in (("max_v_mps", 2.), ("max_omega_rad_s", 8.)):
        value = packet.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 < value <= maximum:
            raise ValueError("invalid mission envelope")
    for key in ("goal_tolerance_m", "yaw_tolerance_rad"):
        value = packet.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            raise ValueError("invalid mission goal tolerance")
    goal = packet.get("goal")
    if packet.get("mode") == "EXPLORE":
        if goal is not None:
            raise ValueError("EXPLORE goal belongs to map selector")
    elif packet.get("mode") in ("NAVIGATE", "FOLLOW_PERSON", "FACE_PERSON"):
        if packet["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"} and goal is None:
            pass
        elif (not isinstance(goal, list) or len(goal) != 3 or any(
                (value is None and index != 2) or (value is not None and
                    (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)))
                for index, value in enumerate(goal))):
            raise ValueError("invalid navigation goal")
    else:
        raise ValueError("invalid navigation mode")
    if packet["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"}:
        for key, bits in (("odom_source_session_id", 64), ("odom_source_pid", 32)):
            if type(packet.get(key)) is not int or not 0 < packet[key] < 2**bits:
                raise ValueError("invalid follow odometry source identity")
        if packet.get("target_id") is not None and (not isinstance(packet["target_id"], str)
                or not 0 < len(packet["target_id"]) <= 256):
            raise ValueError("invalid requested follow identity")
        if packet.get("target_measurement_ns") is not None or packet.get("target_valid_until_ns") is not None:
            raise ValueError("person measurements belong to Following owner")
    elif any(packet.get(key) is not None for key in (
            "target_id", "target_measurement_ns", "target_valid_until_ns")):
        raise ValueError("unexpected follow target")


def velocity_lifetime(packet, *, now_ns, produced_ns, accepted_ns, scan_ns, odom_ns, tf_ns):
    """A fresh ROS stamp cannot renew old physical evidence or an old goal."""
    if not (accepted_ns <= produced_ns <= now_ns and packet["source_ns"] <= produced_ns
            and 0 <= now_ns-packet["source_ns"] <= HEARTBEAT_MAX_AGE_NS
            and all(0 < stamp <= produced_ns and now_ns-stamp <= SENSOR_MAX_AGE_NS
                    for stamp in (scan_ns, odom_ns, tf_ns))):
        return None
    deadline = min(produced_ns+COMMAND_TTL_NS, packet["source_ns"]+HEARTBEAT_MAX_AGE_NS,
                   scan_ns+SENSOR_MAX_AGE_NS,
                   odom_ns+SENSOR_MAX_AGE_NS, tf_ns+SENSOR_MAX_AGE_NS)
    if packet["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"}:
        deadline = min(deadline, packet["target_valid_until_ns"])
    return deadline if now_ns < deadline else None


def controller_goal_parameters(packet):
    cruising = packet["mode"] == "EXPLORE"
    yaw_required = packet["mode"] == "NAVIGATE" and packet["goal"][2] is not None
    # Leave acceptance headroom for the canonical scan-time pose check.
    return (.18 if cruising else packet["goal_tolerance_m"]*.5,
        packet["yaw_tolerance_rad"]*.5 if yaw_required else math.pi)


def controller_progress_angle(packet):
    # A finite heading goal can progress in place. Coverage still needs
    # translation; shortest-angle distance can never reach a full turn.
    yaw_required = packet["mode"] == "NAVIGATE" and packet["goal"][2] is not None
    return .05 if yaw_required else math.tau


def controller_velocity_parameters(packet, limits):
    """Set native RPP translation and initial/terminal rotation independently."""
    max_v, min_v, max_omega = limits
    if (not all(math.isfinite(value) for value in limits)
            or max_v <= 0 or min_v > 0 or max_omega <= 0):
        raise ValueError("invalid controller velocity limits")
    return (min(max_v, packet["max_v_mps"]), min(.8, max_omega, packet["max_omega_rad_s"]))


def bounded_controller_velocity(v, omega, max_v, max_omega):
    """Reduce a native proposal within the mission while preserving its arc.

    RPP limits its heading rotations, but curved tracking has omega=v*curvature
    and no separate angular cap. Scaling down keeps the native checked arc;
    it never amplifies a component or renews command/measurement timestamps.
    """
    scale = min(1., max_v / abs(v) if v else 1., max_omega / abs(omega) if omega else 1.)
    return v*scale, omega*scale


def fallback_status(now_ns, active_until_ns, *, terminal_status, fresh,
                    lifecycle_active, action_active):
    """Do not overwrite an unexpired proposal with a heartbeat-only PENDING.

    Silence retains exactly the original source command and deadline in V3.
    Terminal/cancel/unavailable evidence always revokes it immediately.
    """
    if terminal_status is not None:
        return terminal_status
    if fresh and lifecycle_active and action_active and now_ns < active_until_ns:
        return None
    return "PENDING" if fresh and lifecycle_active else "STALE"


def run(args):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
    from nav2_msgs.msg import BehaviorTreeLog
    from sensor_msgs.msg import LaserScan
    from nav2_msgs.action import NavigateToPose, BackUp, Spin, ComputePathToPose, FollowPath, FollowObject
    from std_msgs.msg import String
    from r2b4_navigation.lifecycle import Nav2LifecycleMonitor
    from rcl_interfaces.srv import SetParametersAtomically
    from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
    from tf2_ros import Buffer, TransformListener, TransformException
    from rclpy.time import Time
    from r2b4_navigation.frontier import Ros2FrontierExplorer
    from r2b4_navigation.room_cruise import RoomCruiseGoals
    from r2b4_navigation.recovery import RoomCruiseRecovery
    from r2b4_navigation.footprint import footprint_check

    path, status_path = Path(args.socket), Path(args.status_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        raise RuntimeError(f"Nav2 navigation socket already owned: {path}")
    ingress = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    ingress.setblocking(False)
    ingress.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * MAX_PACKET_BYTES)
    ingress.bind(str(path))
    os.chmod(path, 0o600)
    generation = time.monotonic_ns()
    ros_offset_ns = time.time_ns()-generation
    state = dict(state="STARTING", pid=os.getpid(), worker_generation=generation,
        motor_authority=False, requests=0, rejected=0, commands=0, cancellations=0,
        map_revision=0, child_goal_id=0, error=None, lifecycle_owner="nav2_lifecycle_manager")
    stopped = False

    def stop(_signal, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    class NavigationBridgeNode(Node):
        # The bridge (including TF/diagnostics) uses fixed endpoint QoS and
        # source-time/lifecycle checks. rclpy's default incompatibility handlers
        # only log warnings, but each adds a waitable to every executor turn.
        # Omit those logs, retaining any explicitly requested event callbacks.
        def create_publisher(self, *values, **options):
            options.setdefault("event_callbacks", PublisherEventCallbacks(use_default_callbacks=False))
            return super().create_publisher(*values, **options)

        def create_subscription(self, *values, **options):
            options.setdefault("event_callbacks", SubscriptionEventCallbacks(use_default_callbacks=False))
            return super().create_subscription(*values, **options)

    # Parameters are declared locally by diagnostics; no remote parameter
    # service is used on this bridge. The controller parameter client below
    # still talks to controller_server through its unchanged ROS service.
    service = args.service
    node = NavigationBridgeNode(f"r2b4_{service}_bridge", start_parameter_services=False)
    frontier = Ros2FrontierExplorer(node, args.frontier_executable, args.frontier_params,
        status_path.parent / "frontier.log", ros_offset_ns)
    geometry = args.robot_geometry
    cruise = RoomCruiseGoals(geometry["body_bounds_m"], geometry["padding_m"])
    recovery = RoomCruiseRecovery(geometry["body_bounds_m"], geometry["padding_m"])
    navigator = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    following = ActionClient(node, FollowObject, "/follow_object")
    backup = ActionClient(node, BackUp, "/backup")
    spin = ActionClient(node, Spin, "/spin")
    planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    goal_parameters = node.create_client(SetParametersAtomically, "/controller_server/set_parameters_atomically")
    following_parameters = node.create_client(SetParametersAtomically, "/following_server/set_parameters_atomically")
    parameter_future, parameter_values, applied_tolerances, parameter_started_ns = None, None, None, 0
    tf_buffer = Buffer()
    # Following needs the latest completed pose. Drop unread old DDS snapshots;
    # tf2's transform history cache and the static subscription remain intact.
    tf_listener = TransformListener(tf_buffer, node, qos=1 if service == "following" else None)
    diagnostics = Nav2Diagnostics(node, generation, ros_offset_ns,
        body_bounds_m=geometry["body_bounds_m"], lidar_xy_m=geometry["lidar_xy_m"])
    lifecycle = Nav2LifecycleMonitor(node, generation, manager=service)
    active = False
    current = None
    request_history = deque(maxlen=24)
    # All action state remains ROS-local. V3 mission identity is echoed only.
    sending, handle, result_future, cancel_future = None, None, None, None
    cancelling, cancel_started_ns, accepted_ns, settle_until_ns = False, 0, 0, 0
    terminal_status = None
    sensor_hold = NavigationSensorHold()
    selected_goal = None
    frontier_goal = None
    action_kind, recovery_cancel = "NAVIGATE", False
    action_generation = 0
    action_binding = None
    map_valid, map_received_ns, map_stamp_ns = False, 0, 0
    scan_ns, odom_ns, tf_ns = 0, 0, 0
    scan_history, odom_history, tf_history = deque(maxlen=32), deque(maxlen=32), deque(maxlen=32)
    sequence, last_status_ns, last_reply_ns = 0, 0, 0
    last_active_until_ns = 0
    velocity_order = NativeVelocityOrder()
    spin_timing = dict(count=0, max_wall_ns=0, max_cpu_ns=0)
    edge_timing = {}
    latest_source_ns = -1
    goal_updates = node.create_publisher(PoseStamped, "/r2b4/nav2/follow_target", 1)
    perception = (FollowingPerception(args.person_config,
        vision_client=VisionClient(args.vision_socket, owner_python=args.vision_owner_python))
        if service == "following" else None)
    person_consumers = None if perception is None else PersonConsumers(perception)
    face_policy = None if perception is None else FacePersonPolicy(
        align_tolerance_rad=args.person_config["face_align_tolerance_rad"],
        release_tolerance_rad=args.person_config["face_release_tolerance_rad"],
        heading_gain=args.person_config["face_heading_gain"],
        minimum_spin_rad_s=args.person_config["face_minimum_spin_rad_s"])
    target_history = deque(maxlen=64)
    last_published_target = None
    last_target_publication_ns = 0
    following_evidence = FollowingEvidenceFence()

    def edge_call(name, function, *values, **options):
        # Fixed call sites in this ROS edge only. Separate CPU work, middleware
        # requests and filesystem waits when a readiness/command deadline slips.
        wall, cpu = time.monotonic_ns(), time.thread_time_ns()
        try:
            return function(*values, **options)
        finally:
            elapsed, used = time.monotonic_ns()-wall, time.thread_time_ns()-cpu
            row = edge_timing.setdefault(name, dict(count=0, max_wall_ns=0, max_cpu_ns=0))
            row["count"] += 1
            row["max_cpu_ns"] = max(row["max_cpu_ns"], used)
            if elapsed > row["max_wall_ns"]:
                row.update(max_wall_ns=elapsed, max_call_started_ns=wall,
                    max_call_cpu_ns=used)

    def stamp_ns(message):
        return message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec-ros_offset_ns

    def reply(status, *, produced_ns=None, valid_until_ns=None, v=0., omega=0., evidence=None,
              binding=None, controlled_stop=False):
        nonlocal sequence, last_reply_ns, last_active_until_ns
        if current is None:
            return
        packet, address = current if binding is None else binding
        now = time.monotonic_ns()
        produced_ns = now if produced_ns is None else produced_ns
        if produced_ns < packet["source_ns"]:
            return
        sequence += 1
        output = {key: packet[key] for key in ("mission_id", "goal_id", "source_ns",
            "source_tick_id", "odom_generation", "transform_revision")}
        scan_evidence, odom_evidence = (scan_ns, odom_ns) if evidence is None else evidence
        output.update(frame_id=LOCAL_FRAME_ID, status=status, worker_generation=generation,
            command_sequence=sequence, produced_ns=produced_ns,
            valid_until_ns=(max(produced_ns, min(produced_ns+COMMAND_TTL_NS,
                packet["source_ns"]+HEARTBEAT_MAX_AGE_NS))
                if valid_until_ns is None else valid_until_ns),
            scan_measurement_ns=min(scan_evidence, produced_ns), odom_measurement_ns=min(odom_evidence, produced_ns),
            v_mps=v, omega_rad_s=omega,
            selected_goal=packet["goal"] if packet["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"} else selected_goal,
            map_revision=state["map_revision"], child_goal_id=state["child_goal_id"])
        if controlled_stop:
            output["controlled_stop"] = True
        if status == "ACTIVE" and packet["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"}:
            output.update({key: packet[key] for key in (
                "target_id", "target_measurement_ns", "target_valid_until_ns")})
        try:
            ingress.sendto(encode_packet(output), address)
            last_reply_ns = now
            last_active_until_ns = output["valid_until_ns"] if status == "ACTIVE" else 0
        except OSError:
            state["rejected"] += 1

    def map_callback(message):
        nonlocal map_valid, map_received_ns, map_stamp_ns
        measured = stamp_ns(message)
        cells = message.info.width * message.info.height
        if (message.header.frame_id != GLOBAL_FRAME_ID or not 0 < cells <= args.max_map_cells
                or cells != len(message.data) or not math.isfinite(message.info.resolution)
                or message.info.resolution <= 0 or not 0 <= time.monotonic_ns()-measured <= 6_000_000_000):
            map_valid = False
            return
        p, q = message.info.origin.position, message.info.origin.orientation
        if (not all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                or abs(sum(value*value for value in (q.x, q.y, q.z, q.w))-1.) > .01):
            map_valid = False
            return
        # Only freshness/revision scalars of the SLAM map stay here. Frontier
        # search and all path/collision work remain with ROS2/Nav2.
        map_valid = True
        map_received_ns = time.monotonic_ns()
        map_stamp_ns = measured
        state["map_revision"] += 1
        diagnostics.observe_map(message, measured, "slam")

    def coverage_costmap_callback(message):
        measured = stamp_ns(message)
        cells = message.info.width*message.info.height
        p, q = message.info.origin.position, message.info.origin.orientation
        if (message.header.frame_id == GLOBAL_FRAME_ID and 0 < cells <= args.max_map_cells
                and cells == len(message.data) and math.isfinite(message.info.resolution)
                and message.info.resolution > 0 and 0 <= time.monotonic_ns()-measured <= 3_000_000_000
                and all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                and abs(q.x)+abs(q.y) <= 1e-6 and abs(p.z) <= 1e-6
                and abs(q.z*q.z+q.w*q.w-1.) <= .01):
            cruise.update_costmap(message, measured)
            diagnostics.observe_map(message, measured, "global_costmap")

    def local_costmap_callback(message):
        measured = stamp_ns(message)
        cells = message.info.width*message.info.height
        p, q = message.info.origin.position, message.info.origin.orientation
        if (message.header.frame_id == LOCAL_FRAME_ID and 0 < cells <= args.max_map_cells
                and cells == len(message.data) and math.isfinite(message.info.resolution)
                and message.info.resolution > 0 and 0 <= time.monotonic_ns()-measured <= 3_000_000_000
                and all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                and abs(q.x)+abs(q.y) <= 1e-6 and abs(p.z) <= 1e-6
                and abs(q.z*q.z+q.w*q.w-1.) <= .01):
            diagnostics.observe_map(message, measured, "local_costmap")

    def scan_callback(message, info):
        nonlocal scan_ns
        callback = time.monotonic_ns()
        measured = stamp_ns(message)
        diagnostics.observe_callback("scan", measured, callback, info, wall_ns=time.time_ns())
        require_sensor_time(measured)
        if (message.header.frame_id == "r2b4_laser"
                and 0 <= time.monotonic_ns()-measured <= SENSOR_MAX_AGE_NS
                and 16 <= len(message.ranges) <= 2048
                and math.isfinite(message.range_min) and math.isfinite(message.range_max)
                and 0 < message.range_min < message.range_max
                and math.isfinite(message.angle_increment) and message.angle_increment > 0
                and all(math.isnan(value) or value == math.inf or message.range_min <= value <= message.range_max
                        for value in message.ranges)):
            scan_ns = max(scan_ns, measured)
            diagnostics.observe_scan(message, measured)
            if perception is not None:
                x, y = geometry["lidar_xy_m"]
                perception.add_scan(measured, tuple((x+value*math.cos(message.angle_min+i*message.angle_increment),
                    y+value*math.sin(message.angle_min+i*message.angle_increment))
                    for i, value in enumerate(message.ranges) if math.isfinite(value)))
            if not scan_history or measured > scan_history[-1]:
                scan_history.append(measured)

    def odom_callback(message, info):
        nonlocal odom_ns
        callback = time.monotonic_ns()
        measured = stamp_ns(message)
        diagnostics.observe_callback("odometry", measured, callback, info, wall_ns=time.time_ns())
        require_sensor_time(measured)
        p, q, twist = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
        if (message.header.frame_id == LOCAL_FRAME_ID and message.child_frame_id == "base_link"
                and 0 <= time.monotonic_ns()-measured <= SENSOR_MAX_AGE_NS
                and all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                    twist.linear.x, twist.angular.z))
                and abs(sum(value*value for value in (q.x, q.y, q.z, q.w))-1.) <= .01):
            if measured >= odom_ns:
                diagnostics.local_pose = (measured, (p.x, p.y,
                    math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
            odom_ns = max(odom_ns, measured)
            diagnostics.observe_odometry(message, measured)
            if not odom_history or measured > odom_history[-1]:
                odom_history.append(measured)

    def velocity_callback(message, info, *, following_command=False, standoff_command=False,
                          target_measurement_ns=None):
        callback = time.monotonic_ns()
        diagnostics.observe_callback("command", stamp_ns(message), callback, info, wall_ns=time.time_ns())
        diagnostics.observe_command(message, stamp_ns(message), time.monotonic_ns())
        if (current is None or handle is None or cancelling or not active
                or terminal_status is not None or action_kind == "PLAN_DETOUR"
                or (current[0]["mode"] == "FOLLOW_PERSON") != following_command):
            return
        if current[0]["mode"] == "EXPLORE" and cruise.phase == "FRONTIER" and (frontier_goal is None
                or frontier_goal is not frontier.proposal or frontier_goal.completion.done()):
            return
        now, produced = time.monotonic_ns(), stamp_ns(message)
        # Controller and behavior publishers may be interleaved by DDS. An
        # older command, including zero, cannot revoke a newer accepted one.
        zero = message.twist.linear.x == message.twist.angular.z == 0.
        if not velocity_order.newer(produced, zero=zero, standoff=standoff_command,
                action=action_generation, following=following_command):
            return
        if produced < accepted_ns:
            # A queued command from before the current action acceptance is
            # not its result. Silence cannot renew the last command; an
            # explicit zero still revokes it immediately.
            return
        if following_command and zero and not standoff_command:
            # A native hard zero revokes this action even when its target or
            # physical sensors have expired. Negative authority needs no fresh
            # range measurement; a later positive cannot revive this action.
            if 0 < produced <= now and velocity_order.accept(produced, zero=True,
                    standoff=False, action=action_generation, following=True):
                reply("STALE")
            return
        # ROS queues can deliver a newer sensor callback before an older cmd.
        # Use already-observed measurements that existed at command production.
        evidence = [next((stamp for stamp in reversed(history) if stamp <= produced), 0)
                    for history in (scan_history, odom_history, tf_history)]
        binding = velocity_request(request_history, current, produced)
        if following_command:
            target = next((target for published, target in reversed(target_history)
                if published <= produced and target.measurement_ns == target_measurement_ns), None)
            if binding is None or target is None or not following_evidence.permits(target.measurement_ns):
                binding = None
            else:
                packet, address = binding
                binding = ({**packet, "goal": [target.x_m, target.y_m, None], "target_id": target.track_id,
                    "target_measurement_ns": target.measurement_ns,
                    "target_valid_until_ns": target.valid_until_ns}, address)
        # A fresh native command is qualified by the locked person's original
        # measurement lifetime at production, plus its current liveness. This
        # does not label the controller's existing path as newly planned.
        deadline = None if binding is None else velocity_lifetime(binding[0], now_ns=now,
            produced_ns=produced, accepted_ns=accepted_ns,
            scan_ns=evidence[0], odom_ns=evidence[1], tf_ns=evidence[2])
        if deadline is not None and current[0]["mode"] == "FOLLOW_PERSON":
            target = perception.target
            deadline = min(deadline, target.valid_until_ns) if target is not None else None
            if deadline is None or now >= deadline:
                deadline = None
        v, omega = message.twist.linear.x, message.twist.angular.z
        if (deadline is None or message.header.frame_id not in ("", "base_link")
                or standoff_command and message.header.frame_id != "base_link"
                or standoff_command and (v != 0. or omega != 0.)
                or standoff_command and any(value != 0. for value in (message.twist.linear.y,
                    message.twist.linear.z, message.twist.angular.x, message.twist.angular.y))
                or not math.isfinite(v) or not math.isfinite(omega)
                or any(abs(value) > 1e-8 for value in (message.twist.linear.y,
                    message.twist.linear.z, message.twist.angular.x, message.twist.angular.y))):
            reply("STALE")
            return
        if action_kind == "SPIN":
            limited = spin_velocity(recovery.selected, v, omega,
                min(current[0]["max_omega_rad_s"], args.controller_limits[2]))
            if limited is None:
                reply("STALE")
                return
            v, omega = limited
        v, omega = bounded_controller_velocity(v, omega,
            min(current[0]["max_v_mps"], args.controller_limits[0]),
            min(current[0]["max_omega_rad_s"], args.controller_limits[2]))
        if not velocity_order.accept(produced, zero=zero, standoff=standoff_command,
                action=action_generation, following=following_command):
            return
        reply("ACTIVE", produced_ns=produced, valid_until_ns=deadline, v=v, omega=omega,
              evidence=evidence[:2], binding=binding,
              controlled_stop=standoff_command)
        state["commands"] += 1

    def following_velocity_callback(wire_message, info):
        nonlocal terminal_status
        try:
            command = decode_following_command(wire_message.data, ros_offset_ns=ros_offset_ns)
        except (ValueError, TypeError, OverflowError) as exc:
            if current is not None:
                reply("INVALID")
                terminal_status = "INVALID"
                begin_cancel(time.monotonic_ns())
            state["last_rejection"] = str(exc)[:128]
            return
        message = TwistStamped()
        stamp = command.produced_ns + ros_offset_ns
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        message.header.frame_id = "base_link"
        message.twist.linear.x, message.twist.angular.z = float(command.v_mps), float(command.omega_rad_s)
        velocity_callback(message, info, following_command=True, standoff_command=command.controlled_stop,
            target_measurement_ns=command.target_measurement_ns)

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    if service == "navigation":
        node.create_subscription(OccupancyGrid, "/map", map_callback, qos)
        node.create_subscription(OccupancyGrid, "/global_costmap/costmap", coverage_costmap_callback, qos)
        node.create_subscription(OccupancyGrid, "/local_costmap/costmap", local_costmap_callback, qos)
    # Freshness evidence is latest-value state. SensorData's default depth of
    # five retains up to 100ms of old odometry after a delayed ROS turn, causing
    # avoidable command revocation even when newer measurements are available.
    latest_sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    scan_qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT) if service == "following" else latest_sensor_qos
    node.create_subscription(LaserScan, "/r2b4/slam/scan", scan_callback, scan_qos)
    node.create_subscription(Odometry, "/r2b4/odom", odom_callback, latest_sensor_qos)
    if service == "following":
        node.create_subscription(String, PERSON_ODOMETRY_TOPIC,
            lambda message: perception.receive_odometry(message.data, now_ns=time.monotonic_ns()), scan_qos)
        node.create_subscription(String, "/r2b4/nav2/follow_proposal", following_velocity_callback, 1)
    else:
        node.create_subscription(TwistStamped, "/r2b4/nav2/cmd_vel", velocity_callback, 1)
        node.create_subscription(TwistStamped, "/r2b4/nav2/raw_cmd_vel",
            lambda message: diagnostics.observe_raw_command(message, stamp_ns(message), time.monotonic_ns()), 1)
        node.create_subscription(String, "/r2b4/nav2/motion_evidence",
            lambda message: diagnostics.observe_motion_evidence(message.data, time.monotonic_ns()), 4)
        node.create_subscription(RosPath, "/plan",
            lambda message: diagnostics.observe_path(message, stamp_ns(message)), 1)
        node.create_subscription(BehaviorTreeLog, "/behavior_tree_log",
            lambda message: diagnostics.observe_recovery(message, time.monotonic_ns()), 4)

    def navigation_feedback(message, child_id, mission_id, action_id):
        # ActionClient dispatch already correlates feedback to its goal UUID.
        if action_id != action_generation or current is None:
            return
        feedback = message.feedback
        diagnostics.recovery_feedback = {
            "received_monotonic_ns": time.monotonic_ns(),
            "child_goal_id": child_id, "mission_id": mission_id,
            "goal_uuid": bytes(message.goal_id.uuid).hex(),
            "number_of_recoveries": int(feedback.number_of_recoveries),
            "distance_remaining_m": float(feedback.distance_remaining)}
        if action_kind == "NAVIGATE":
            recovery.feedback(float(feedback.distance_remaining), time.monotonic_ns())

    def following_feedback(message, action_id):
        if action_id == action_generation and current is not None and not cancelling:
            state["following_state"] = int(message.feedback.state)

    def begin_cancel(now, *, stop_frontier=True):
        nonlocal cancelling, cancel_started_ns, cancel_future, last_active_until_ns
        if last_active_until_ns:
            # Revoke an internal child's cached velocity before cancelling the
            # ROS action. Explicit CANCELLED/STALE replies already clear this.
            reply("PENDING")
        last_active_until_ns = 0
        if stop_frontier:
            edge_call("frontier_stop", frontier.stop)
        if not cancelling and (sending is not None or handle is not None):
            cancelling, cancel_started_ns = True, now
            state["cancellations"] += 1
            if handle is not None:
                cancel_future = edge_call("cancel_request", handle.cancel_goal_async)

    def finish_navigation(succeeded, error_code, now):
        nonlocal selected_goal, frontier_goal, terminal_status, settle_until_ns
        terminal_status = "SUCCEEDED" if succeeded else "FAILED"
        if current[0]["mode"] == "EXPLORE":
            if cruise.phase == "COVERAGE":
                cruise.finish(selected_goal, succeeded, now)
            frontier.finish(frontier_goal, "SUCCEEDED" if succeeded else "ABORTED", error_code)
            selected_goal, frontier_goal, terminal_status = None, None, None
            settle_until_ns = now if succeeded else now+150_000_000
        reply("PENDING" if current[0]["mode"] == "EXPLORE" else terminal_status)
        recovery.reset()

    def goal_pose(values, source_ns=None, frame_id=GLOBAL_FRAME_ID):
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        # A fixed map goal is enduring knowledge, not a sensor sample. Jazzy's
        # controller retains the last path pose's stamp for goal TF lookups;
        # pinning it to admission time can outlive TF history during a HOLD.
        # Zero requests the latest transform. Measured following targets keep
        # their original, explicitly supplied source time.
        pose.header.stamp = (Time().to_msg() if source_ns is None
            else Time(nanoseconds=source_ns+ros_offset_ns).to_msg())
        pose.pose.position.x, pose.pose.position.y = map(float, values[:2])
        yaw = values[2]
        if yaw is None and robot_pose is not None:
            yaw = math.atan2(values[1]-robot_pose[1], values[0]-robot_pose[0])
        yaw = yaw or 0.
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return pose

    def update_follow_goal():
        nonlocal selected_goal, last_published_target, last_target_publication_ns
        if (current is None or current[0]["mode"] != "FOLLOW_PERSON"
                or cancelling or handle is None or terminal_status is not None):
            return
        target = perception.target
        if target is None or time.monotonic_ns() >= target.valid_until_ns:
            return
        if last_published_target is not None and target.measurement_ns == last_published_target.measurement_ns:
            if target != last_published_target:
                raise RuntimeError("FOLLOW_TARGET_MEASUREMENT_REWRITTEN")
            if time.monotonic_ns()-last_target_publication_ns < 50_000_000:
                return
        selected_goal = [target.x_m, target.y_m, None]
        # Record before publish; native output must reference exactly this
        # immutable measurement, even when a newer target callback arrives.
        published = time.monotonic_ns()
        last_target_publication_ns = published
        target_history.append((published, target))
        last_published_target = target
        # A FollowObject subscriber is created after action acceptance. Repeat
        # this same immutable measurement until it arrives; repetition renews
        # neither measurement age nor motion validity.
        goal_updates.publish(goal_pose([target.x_m, target.y_m, 0.], target.measurement_ns, LOCAL_FRAME_ID))
        state["follow_goal_updates"] = state.get("follow_goal_updates", 0) + 1

    def dispatch_navigation(values, kind="NAVIGATE"):
        nonlocal sending, action_kind, action_generation, action_binding
        dispatch_ns = time.monotonic_ns()
        if (current is None or dispatch_ns-current[0]["source_ns"] > HEARTBEAT_MAX_AGE_NS
                or (current[0]["mode"] == "FOLLOW_PERSON"
                    and (perception.target is None or dispatch_ns >= perception.target.valid_until_ns))
                or any(not 0 < stamp <= dispatch_ns or dispatch_ns-stamp > SENSOR_MAX_AGE_NS
                       for stamp in (scan_ns, odom_ns, tf_ns))):
            return False
        next_generation = action_generation+1
        action_kind = kind
        action_generation = next_generation
        action_binding = current[0], state["child_goal_id"]
        diagnostics.recovery_feedback = None
        if current[0]["mode"] == "FOLLOW_PERSON":
            goal = FollowObject.Goal()
            goal.pose_topic = "/r2b4/nav2/follow_target"
            # The native server owns continuous following and pose filtering.
            # A range gap revokes guidance, not this action's visual identity.
            sending = edge_call("following_request", following.send_goal_async, goal,
                feedback_callback=lambda message, action_id=next_generation: following_feedback(message, action_id))
            state["following_dispatches"] = state.get("following_dispatches", 0) + 1
        else:
            goal = NavigateToPose.Goal()
            goal.pose = goal_pose(values)
            goal.behavior_tree = args.behavior_tree
            sending = edge_call("navigate_request", navigator.send_goal_async, goal, feedback_callback=(
                lambda message, child_id=state["child_goal_id"], mission_id=current[0]["mission_id"], action_id=next_generation:
                    navigation_feedback(message, child_id, mission_id, action_id)))
        reply("PENDING")
        return True

    def check_detour_path(path, now):
        grid = diagnostics.maps.get("local_costmap")
        summary = diagnostics.map_summaries.get("local_costmap", {})
        if (grid is None or robot_pose is None or diagnostics.local_pose is None
                or any(not 0 < stamp <= now or now-stamp > SENSOR_MAX_AGE_NS for stamp in (odom_ns, tf_ns))
                or path.header.frame_id != GLOBAL_FRAME_ID
                or not 0 <= now-summary.get("measurement_monotonic_ns", 0) <= 500_000_000
                or len(path.poses) < 2 or len(path.poses) > 256):
            return dict(reason="detour_path_or_local_map_unavailable")
        local = diagnostics.local_pose[1]
        rotation = local[2]-robot_pose[2]
        c, s = math.cos(rotation), math.sin(rotation)
        previous, samples = None, 0
        for stamped in path.poses:
            if stamped.header.frame_id not in ("", GLOBAL_FRAME_ID):
                return dict(reason="detour_path_frame")
            p, q = stamped.pose.position, stamped.pose.orientation
            dx, dy = p.x-robot_pose[0], p.y-robot_pose[1]
            pose = (local[0]+c*dx-s*dy, local[1]+s*dx+c*dy,
                math.atan2(2*q.w*q.z, 1-2*q.z*q.z)+rotation)
            if previous is None:
                previous = local
            angle = math.atan2(math.sin(pose[2]-previous[2]), math.cos(pose[2]-previous[2]))
            # Bound every corner's displacement between checked poses.
            radius = max(math.hypot(x, y) for x in (geometry["body_bounds_m"][0]-geometry["padding_m"], geometry["body_bounds_m"][1]+geometry["padding_m"])
                for y in (geometry["body_bounds_m"][2]-geometry["padding_m"], geometry["body_bounds_m"][3]+geometry["padding_m"]))
            steps = max(1, math.ceil((math.hypot(pose[0]-previous[0], pose[1]-previous[1])+radius*abs(angle))/(grid.info.resolution*.5)))
            samples += steps
            if samples > 512:
                return dict(reason="detour_path_sample_budget")
            for index in range(steps+1):
                t = index/steps
                interpolated = (previous[0]+t*(pose[0]-previous[0]),
                    previous[1]+t*(pose[1]-previous[1]), previous[2]+t*angle)
                blocking = footprint_check(grid, *interpolated, geometry["body_bounds_m"],
                    geometry["padding_m"]+grid.info.resolution*.25)
                if blocking is not None:
                    return dict(blocking, path_sample=samples-steps+index,
                        map_measurement_ns=summary["measurement_monotonic_ns"])
            previous = pose
        return None

    # Keep this ROS edge registered across turns. rclpy.spin_once(node) adds
    # and removes it every call, forcing unnecessary wait-set rebuilds.
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    status_writer = Nav2StatusWriter(status_path)
    try:
        while not stopped and rclpy.ok():
            spin_wall, spin_cpu = time.monotonic_ns(), time.thread_time_ns()
            # ROS callbacks wake immediately; the independent socket ingress
            # is checked within 10 ms when ROS is idle (50 Hz motion demand,
            # 10 Hz replies). Avoid rebuilding an idle wait set at 500 Hz in
            # both navigation and Following. Canonical STOP is independent.
            executor.spin_once(timeout_sec=.01)
            elapsed, used = time.monotonic_ns()-spin_wall, time.thread_time_ns()-spin_cpu
            spin_timing.update(count=spin_timing["count"]+1,
                max_wall_ns=max(spin_timing["max_wall_ns"], elapsed),
                max_cpu_ns=max(spin_timing["max_cpu_ns"], used), last_wall_ns=elapsed, last_cpu_ns=used)
            now = time.monotonic_ns()
            frontier.poll()
            active = edge_call("lifecycle_poll", lifecycle.poll, now)
            state["state"] = "RUNNING" if active else "STARTING"
            robot_pose = None
            try:
                transform = edge_call("pose_lookup", tf_buffer.lookup_transform,
                    LOCAL_FRAME_ID if current is not None and current[0]["mode"] == "FOLLOW_PERSON"
                        else GLOBAL_FRAME_ID, "base_link", Time())
                tf_ns = stamp_ns(transform)
                if not tf_history or tf_ns > tf_history[-1]:
                    tf_history.append(tf_ns)
                p = transform.transform.translation
                q = transform.transform.rotation
                robot_pose = p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            except TransformException:
                tf_ns = 0
            if 0 < tf_ns <= now and now-tf_ns <= SENSOR_MAX_AGE_NS:
                cruise.observe_pose(robot_pose, now)
            # Only four small packets are decoded per ROS turn.
            for _ in range(4):
                try:
                    data, address = ingress.recvfrom(MAX_PACKET_BYTES+1)
                except BlockingIOError:
                    break
                try:
                    packet = decode_packet(data)
                    # TF/ROS work above may have yielded the CPU since the
                    # loop timestamp. Validate against actual receipt time.
                    now = time.monotonic_ns()
                    if packet.get("operation") == READINESS_OPERATION:
                        send_readiness(ingress, packet, address, service=service,
                            state=state["state"], lifecycle=lifecycle.snapshot(now), now_ns=now)
                        continue
                    if packet.get("operation") in PERSON_OPERATIONS:
                        if person_consumers is None:
                            raise ValueError("person state belongs to Following service")
                        if not reply_person_observation(ingress, packet, address, person_consumers, now):
                            state["rejected"] += 1
                        continue
                    validate_request(packet, now)
                    if packet["operation"] != "CANCEL" and ((packet["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"})
                            != (service == "following")):
                        raise ValueError("request belongs to another navigation service")
                except (ValueError, KeyError, TypeError, OverflowError) as exc:
                    state["rejected"] += 1
                    state["last_rejection"] = str(exc)[:128]
                    continue
                state["requests"] += 1
                if packet["operation"] == "CANCEL":
                    if current is not None and all(packet[key] == current[0][key] for key in ("mission_id", "goal_id")):
                        reply("CANCELLED")
                        begin_cancel(now)
                        cruise.stop()
                        recovery.reset()
                        current, selected_goal, terminal_status, frontier_goal = None, None, None, None
                        sensor_hold.active = False
                        request_history.clear()
                        if perception is not None:
                            perception.end_motion()
                            perception.release("motion")
                            face_policy.reset()
                            target_history.clear()
                            last_published_target = None
                    continue
                if packet["source_ns"] <= latest_source_ns:
                    continue
                latest_source_ns = packet["source_ns"]
                same = current is not None and same_navigation_session(packet, current[0])
                if same and packet["source_ns"] <= current[0]["source_ns"]:
                    continue
                if not same:
                    request_history.clear()
                    if perception is not None:
                        perception.start(packet["odom_generation"], packet.get("target_id"),
                            source_session_id=packet["odom_source_session_id"], source_pid=packet["odom_source_pid"],
                            mode=packet["mode"])
                        face_policy.reset()
                        target_history.clear()
                        last_published_target = None
                    begin_cancel(now)
                    cruise.stop()
                    recovery.reset()
                    recovery_cancel = False
                    selected_goal, terminal_status, frontier_goal = None, None, None
                    if sensor_hold.episodes:
                        state['last_sensor_hold'] = sensor_hold.snapshot()
                    sensor_hold = NavigationSensorHold()
                current = packet, address
                request_history.append(current)
                update_follow_goal()
                if packet["mode"] == "EXPLORE":
                    session = tuple(packet[key] for key in ("mission_id", "goal_id", "odom_generation"))
                    cruise.begin(session)
                    # Overlap ROS discovery/costmap warmup with mission
                    # admission. Actual Nav2 dispatch below still requires
                    # fresh sensors/map/TF and applied mission tolerances.
                    if cruise.phase == "FRONTIER":
                        edge_call("frontier_start", frontier.start, session)
            if current is not None and now-current[0]["source_ns"] > HEARTBEAT_MAX_AGE_NS:
                reply("STALE")
                begin_cancel(now)
                cruise.stop()
                recovery.reset()
                recovery_cancel = False
                current, selected_goal, terminal_status, frontier_goal = None, None, None, None
                sensor_hold.active = False
                request_history.clear()
                if perception is not None:
                    perception.end_motion()
                    perception.release("motion")
                    face_policy.reset()
                    target_history.clear()
                    last_published_target = None
            if perception is not None:
                person_consumers.expire(now)
                edge_call("perception_poll", perception.poll, now)
            if current is not None and current[0]["mode"] in {"FOLLOW_PERSON", "FACE_PERSON"}:
                target = perception.target
                if perception.error:
                    terminal_status = "FAILED"
                    reply("FAILED")
                    begin_cancel(now)
                elif target is None:
                    if last_published_target is not None:
                        following_evidence.hold(last_published_target.measurement_ns)
                    if perception.target_observation is not None:
                        following_evidence.hold(perception.target_observation["measurement_ns"])
                    if sending is not None or handle is not None:
                        if last_active_until_ns:
                            state["last_follow_hold"] = dict(measurement_ns=now,
                                reason=perception.hold_reason,
                                target_observation=perception.target_observation)
                        if last_active_until_ns or now-last_reply_ns >= 50_000_000:
                            reply("STALE")
                        if (perception.bound_track_id is not None
                                and not perception.bound_identity_valid(now)):
                            terminal_status = "FAILED"
                            state["last_rejection"] = "TARGET_IDENTITY_EXPIRED"
                            reply("FAILED")
                            begin_cancel(now)
                else:
                    update_follow_goal()
            face_mode = current is not None and current[0]["mode"] == "FACE_PERSON"
            if face_mode and not cancelling and sending is None and handle is None:
                packet = current[0]
                pose = perception.poses.samples[-1] if perception.poses is not None and perception.poses.samples else None
                proposal = face_policy.propose(perception.target, pose, now_ns=now,
                    maximum_omega_rad_s=min(packet["max_omega_rad_s"], args.controller_limits[2]))
                if perception.error:
                    reply("FAILED")
                elif proposal is None or any(not 0 < stamp <= now or now-stamp >= SENSOR_MAX_AGE_NS
                        for stamp in (scan_ns, odom_ns, tf_ns)):
                    if now-last_reply_ns >= 50_000_000:
                        reply("STALE")
                elif now-last_reply_ns >= 50_000_000:
                    target = perception.target
                    bound_packet = {**packet, "goal": [target.x_m, target.y_m, None],
                        "target_id": target.track_id, "target_measurement_ns": target.measurement_ns,
                        "target_valid_until_ns": target.valid_until_ns}
                    until = velocity_lifetime(bound_packet, now_ns=now, produced_ns=now,
                        accepted_ns=packet["source_ns"], scan_ns=scan_ns, odom_ns=odom_ns, tf_ns=tf_ns)
                    if until is not None:
                        reply("ACTIVE", produced_ns=now, valid_until_ns=until, omega=proposal[0],
                            controlled_stop=proposal[1], binding=(bound_packet, current[1]))
            sensors_fresh = all(0 < stamp <= now and now-stamp <= SENSOR_MAX_AGE_NS
                for stamp in (scan_ns, odom_ns, tf_ns))
            if (current is not None and current[0]["mode"] in ("NAVIGATE", "FOLLOW_PERSON")
                    and terminal_status is None and not sensor_hold.active
                    and not cancelling and (sending is not None or handle is not None)
                    and not (result_future is not None and result_future.done())
                    and not sensors_fresh):
                # Cancel before the native controller aborts on a missing scan
                # or TF. Retain the goal, never a cached controller command.
                sensor_hold.begin(now)
                reply("STALE")
                begin_cancel(now)
            if (current is not None and current[0]["mode"] == "EXPLORE"
                    and cruise.phase == "FRONTIER" and frontier.complete):
                # A completed map is normal: frontier discovery gives way to
                # persistent known-room coverage, without a V3 NO_PATH fault.
                cruise.enter_coverage()
                recovery.reset()
                recovery_cancel = False
                begin_cancel(now)
                selected_goal, frontier_goal, terminal_status = None, None, None
            if (current is not None and current[0]["mode"] == "EXPLORE"
                    and cruise.phase == "FRONTIER"
                    and frontier_goal is not None and frontier_goal is not frontier.proposal):
                # Upstream preemption/cancel revokes the old child's velocity
                # immediately. Wait for real Nav2 cancellation before dispatch.
                begin_cancel(now, stop_frontier=False)
                recovery.reset()
                recovery_cancel = False
                selected_goal, frontier_goal = None, None
            if sending is not None and sending.done():
                accepted_handle = sending.result()
                sending = None
                if accepted_handle is None or not accepted_handle.accepted:
                    if cancelling:
                        handle = None
                        cancelling, settle_until_ns = False, now+150_000_000
                        recovery_cancel = False
                    elif current is not None:
                        handle = None
                        diagnostics.record_error(now, "GOAL_REJECTED", 900, goal_id=state["child_goal_id"])
                        if action_kind != "NAVIGATE":
                            recovery.action_finished(False, None, now)
                        elif current[0]["mode"] == "EXPLORE":
                            recovery.begin(selected_goal, now, "navigation_goal_rejected")
                        else:
                            terminal_status = "NO_PATH"
                else:
                    handle = accepted_handle
                    accepted_ns = now
                    last_active_until_ns = 0
                    result_future = edge_call("result_request", handle.get_result_async)
                    last_published_target = None
                    update_follow_goal()
                    if cancelling:
                        cancel_future = edge_call("cancel_request", handle.cancel_goal_async)
            if result_future is not None and result_future.done():
                envelope = result_future.result()
                if action_binding is not None:
                    diagnostics.observe_action_result(now, envelope, request=action_binding[0],
                        action_kind=action_kind, action_generation=action_generation,
                        child_goal_id=action_binding[1], cancel_requested=cancelling)
                    action_binding = None
                handle, result_future, cancel_future = None, None, None
                succeeded = envelope.status == 4 and getattr(envelope.result, "error_code", 0) == 0
                if cancelling:
                    cancelling, settle_until_ns = False, now+150_000_000
                    # Wait for terminal action state, not merely cancel ACK.
                    if recovery_cancel and current is not None:
                        recovery_cancel = False
                        if succeeded and action_kind == "NAVIGATE":
                            recovery.resolve(now, "original_goal_reached_during_cancel")
                            finish_navigation(True, 0, now)
                        elif action_kind != "NAVIGATE" and recovery.state == "EXECUTING":
                            recovery.action_finished(False, None, now)
                    else:
                        recovery_cancel = False
                elif current is not None:
                    local_pose = None if diagnostics.local_pose is None else diagnostics.local_pose[1]
                    if action_kind == "PLAN_DETOUR":
                        if succeeded:
                            diagnostics.observe_path(envelope.result.path, stamp_ns(envelope.result.path))
                        blocking = None if not succeeded else edge_call("detour_path_check", check_detour_path, envelope.result.path, now)
                        valid = succeeded and blocking is None
                        recovery.event(now, "detour_plan_checked", candidate=recovery.selected["name"],
                            ok=valid, first_blocking=blocking,
                            rejecting_component=None if valid else "nav2_planner_or_rc_path_check",
                            error_code=int(getattr(envelope.result, "error_code", 0)),
                            error_message=str(getattr(envelope.result, "error_msg", ""))[:192],
                            path=diagnostics.path,
                            reason="plan_safe" if valid else "smac_plan_failed" if not succeeded else "footprint_blocked")
                        if valid:
                            if not dispatch_navigation(recovery.selected["goal"], "DETOUR"):
                                recovery.action_finished(False, local_pose, time.monotonic_ns())
                        else:
                            recovery.action_finished(False, local_pose, now)
                    elif action_kind != "NAVIGATE":
                        recovery.event(now, "native_action_result", action_kind=action_kind,
                            rejecting_component=None if succeeded else
                                "nav2_behavior_server" if action_kind in ("BACKUP", "SPIN") else "nav2_bt_navigator",
                            status=int(envelope.status), error_code=int(getattr(envelope.result, "error_code", 0)),
                            error_message=str(getattr(envelope.result, "error_msg", ""))[:192],
                            robot_pose=None if local_pose is None else list(local_pose),
                            requested_maneuver=recovery.selected,
                            first_blocking=None, native_internal_trajectory_exposed=False)
                        recovery.action_finished(succeeded, local_pose, now)
                        settle_until_ns = now+150_000_000
                    elif succeeded:
                        recovery.resolve(now, "original_goal_reached")
                        finish_navigation(True, 0, now)
                    elif current[0]["mode"] == "EXPLORE":
                        if (cruise.phase == "COVERAGE" and envelope.result.error_code in (
                                FollowPath.Result.FAILED_TO_MAKE_PROGRESS,
                                FollowPath.Result.PATIENCE_EXCEEDED,
                                ComputePathToPose.Result.NO_VALID_PATH)):
                            # Coverage destinations are discretionary. A spin
                            # cannot make an unreachable sector necessary; try
                            # another sector after the native BT costmap retry.
                            finish_navigation(False, envelope.result.error_code, now)
                        else:
                            if recovery.state == "VERIFY":
                                recovery.counts["verification_failed"] += 1
                                recovery.event(now, "verification_navigation_failed")
                            recovery.begin(selected_goal, now, "navigation_failed")
                            settle_until_ns = now+150_000_000
                    else:
                        if current[0]["mode"] == "FOLLOW_PERSON":
                            failure_status = following_failure_status(sensor_hold, now,
                                result_status=envelope.status, error_code=envelope.result.error_code,
                                tf_error_code=FollowObject.Result.TF_ERROR)
                            if failure_status == "STALE":
                                # result_future is complete and its handle is
                                # cleared above. Keep the perception session and
                                # subject binding; only new physical evidence
                                # and heartbeat may dispatch the next action.
                                reply("STALE")
                            else:
                                finish_navigation(False, envelope.result.error_code, now)
                        else:
                            finish_navigation(False, envelope.result.error_code, now)
            if cancelling and now-cancel_started_ns > 2_000_000_000:
                raise RuntimeError("NAV2_CANCELLATION_TIMEOUT")
            if parameter_future is not None:
                if parameter_future.done():
                    response = parameter_future.result()
                    if response is None or not response.result.successful:
                        raise RuntimeError("NAV2_GOAL_TOLERANCE_REJECTED")
                    applied_tolerances, parameter_future = parameter_values, None
                elif now-parameter_started_ns > 2_000_000_000:
                    raise RuntimeError("NAV2_GOAL_TOLERANCE_TIMEOUT")
            is_following = current is not None and current[0]["mode"] == "FOLLOW_PERSON"
            parameter_client = following_parameters if is_following else goal_parameters
            parameter_names = (("controller.v_linear_max", "controller.v_angular_max") if is_following
                else ("goal_checker.xy_goal_tolerance", "goal_checker.yaw_goal_tolerance",
                      "FollowPath.desired_linear_vel", "FollowPath.rotate_to_heading_angular_vel",
                      "progress_checker.required_movement_angle"))
            desired = None if current is None or face_mode else ((
                min(current[0]["max_v_mps"], args.controller_limits[0]),
                min(current[0]["max_omega_rad_s"], args.controller_limits[2])) if is_following else (
                    controller_goal_parameters(current[0])
                    + controller_velocity_parameters(current[0], args.controller_limits)
                    + (controller_progress_angle(current[0]),)))
            if (current is not None and active and not cancelling and sending is None and handle is None
                    and terminal_status is None and not face_mode and now >= settle_until_ns):
                if parameter_future is None and applied_tolerances != desired and parameter_client.service_is_ready():
                    parameters = SetParametersAtomically.Request()
                    parameters.parameters = [Parameter(name=name,
                        value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))
                        for name, value in zip(parameter_names, desired)]
                    parameter_values, parameter_started_ns = desired, now
                    parameter_future = edge_call("parameter_request", parameter_client.call_async, parameters)
            fresh = (sensors_fresh and (is_following and perception.target is not None or not is_following and map_valid
                and 0 <= now-map_received_ns <= 6_000_000_000
                and 0 <= now-map_stamp_ns <= 6_000_000_000))
            if current is not None and sensor_hold.active:
                sensor_hold.revalidate(now, current[0]["source_ns"], (scan_ns, odom_ns, tf_ns),
                    fresh=fresh, action_pending=(cancelling or sending is not None or handle is not None))
                if sensor_hold.exhausted:
                    if terminal_status is None:
                        diagnostics.record_error(now, "SENSOR_HOLD_EXHAUSTED",
                            message=f"episodes={sensor_hold.episodes}; resumes={sensor_hold.resumes}",
                            goal_id=state["child_goal_id"])
                    terminal_status = "FAILED"
                elif sensor_hold.active:
                    fresh = False
            if (current is not None and handle is not None and not cancelling
                    and action_kind != "NAVIGATE" and now-accepted_ns > 8_000_000_000):
                recovery.event(now, "native_action_deadline", action_kind=action_kind)
                recovery_cancel = True
                begin_cancel(now, stop_frontier=False)
            # Expiry is independent of fresh pose/feedback. Sensor loss may
            # hold motion, but must not suspend the recovery attempt's budget.
            if (current is not None and current[0]["mode"] == "EXPLORE"
                    and recovery.state == "VERIFY" and now >= recovery.deadline_ns):
                recovery.verify(None, None, 0, now)
                if handle is not None or sending is not None:
                    recovery_cancel = True
                    begin_cancel(now, stop_frontier=False)
            if (current is not None and current[0]["mode"] == "EXPLORE" and fresh and active
                    and handle is not None and not cancelling and action_kind == "NAVIGATE"
                    and selected_goal is not None and diagnostics.local_pose is not None):
                local_pose = diagnostics.local_pose[1]
                feedback = diagnostics.recovery_feedback or {}
                verified = recovery.verify(local_pose, feedback.get("distance_remaining_m"),
                    feedback.get("received_monotonic_ns", 0), now)
                if verified is False:
                    recovery_cancel = True
                    begin_cancel(now, stop_frontier=False)
            if (current is not None and current[0]["mode"] == "EXPLORE" and fresh and active
                    and not cancelling and sending is None and handle is None
                    and parameter_future is None and applied_tolerances == desired
                    and now >= settle_until_ns and recovery.state == "READY"):
                summary = diagnostics.map_summaries.get("local_costmap", {})
                candidate = edge_call("recovery_choice", recovery.choose, diagnostics.maps.get("local_costmap"),
                    summary.get("measurement_monotonic_ns", 0),
                    None if diagnostics.local_pose is None else diagnostics.local_pose[1], robot_pose, now,
                    max_reverse_mps=min(current[0]["max_v_mps"], -args.controller_limits[1]),
                    max_spin_rad_s=min(current[0]["max_omega_rad_s"], args.controller_limits[2]))
                if candidate is not None:
                    dispatch_ns = time.monotonic_ns()
                    if (dispatch_ns-current[0]["source_ns"] > HEARTBEAT_MAX_AGE_NS
                            or any(dispatch_ns-stamp > SENSOR_MAX_AGE_NS for stamp in (scan_ns, odom_ns, tf_ns))):
                        recovery.tried.discard(candidate["name"])
                        recovery.state = "READY"
                        continue
                    action_kind = candidate["kind"]
                    action_generation += 1
                    action_binding = current[0], state["child_goal_id"]
                    if action_kind == "BACKUP" and backup.server_is_ready():
                        goal = BackUp.Goal()
                        goal.target.x, goal.speed = abs(candidate["v"])*candidate["duration"], abs(candidate["v"])
                        goal.time_allowance.sec = 5
                        sending = edge_call("backup_request", backup.send_goal_async, goal)
                    elif action_kind == "SPIN" and spin.server_is_ready():
                        goal = Spin.Goal()
                        goal.target_yaw = candidate["w"]*candidate["duration"]
                        goal.time_allowance.sec = 5
                        sending = edge_call("spin_request", spin.send_goal_async, goal)
                    elif action_kind == "PLAN_DETOUR" and planner.server_is_ready():
                        goal = ComputePathToPose.Goal()
                        goal.goal, goal.planner_id, goal.use_start = goal_pose(candidate["goal"]), "GridBased", False
                        sending = edge_call("plan_request", planner.send_goal_async, goal)
                    else:
                        recovery.action_finished(False, None, now)
                    reply("PENDING")
            if (current is not None and recovery.state == "EXHAUSTED"
                    and not cancelling and handle is None and sending is None):
                finish_navigation(False, 900, now)
            if (current is not None and active and not cancelling and sending is None and handle is None
                    and terminal_status is None and not face_mode and parameter_future is None
                    and applied_tolerances == desired
                    and now >= settle_until_ns and (following if is_following else navigator).server_is_ready() and fresh
                    and (current[0]["mode"] != "EXPLORE" or cruise.grid is not None
                        and 0 <= now-cruise.grid_ns <= 3_000_000_000)
                    and recovery.state in ("IDLE", "RESOLVED", "VERIFY")):
                packet = current[0]
                if selected_goal is None:
                    if packet["mode"] == "EXPLORE":
                        if cruise.phase == "COVERAGE":
                            selected_goal = edge_call("coverage_choice", cruise.select, robot_pose, now)
                        else:
                            session = tuple(packet[key] for key in ("mission_id", "goal_id", "odom_generation"))
                            if edge_call("frontier_start", frontier.start, session):
                                frontier_goal = frontier.proposal
                                selected_goal = edge_call("frontier_choice", cruise.frontier_destination,
                                    None if frontier_goal is None else frontier_goal.goal, robot_pose, now)
                                if frontier_goal is not None and selected_goal is None:
                                    frontier.finish(frontier_goal, "ABORTED", 900)
                                    selected_goal, frontier_goal = None, None
                    elif is_following:
                        target = perception.target
                        selected_goal = None if target is None else [target.x_m, target.y_m, None]
                    else:
                        selected_goal = packet["goal"]
                    if selected_goal is not None:
                        state["child_goal_id"] += 1
                if selected_goal is not None:
                    # Goal selection can consume an edge turn; never dispatch
                    # with the timestamp captured before that computation.
                    dispatch_ns = time.monotonic_ns()
                    if (dispatch_ns-packet["source_ns"] > HEARTBEAT_MAX_AGE_NS
                            or any(dispatch_ns-stamp > SENSOR_MAX_AGE_NS for stamp in (scan_ns, odom_ns, tf_ns))):
                        continue
                    dispatch_navigation(selected_goal)
                elif now-last_reply_ns >= 100_000_000:
                    reply("PENDING")
            if current is not None and not face_mode and now-last_reply_ns >= 100_000_000:
                status = fallback_status(now, last_active_until_ns,
                    terminal_status=terminal_status, fresh=fresh, lifecycle_active=active,
                    action_active=handle is not None and not cancelling)
                if status is not None:
                    reply(status)
            if now-last_status_ns >= NAV2_SAMPLE_PERIOD_NS:
                # The map->odom TF head is a transform horizon, not a physical
                # measurement. Observe its coverage of odometry without waits.
                try:
                    map_tf = tf_buffer.lookup_transform(GLOBAL_FRAME_ID, LOCAL_FRAME_ID, Time())
                    head = stamp_ns(map_tf)
                    state["transform_observation"] = {
                        "available": True, "observed_monotonic_ns": now,
                        "map_to_odom_head_ns": head, "odom_measurement_ns": odom_ns,
                        "horizon_from_observation_ns": head-now,
                        "odom_headroom_ns": head-odom_ns}
                except TransformException:
                    state["transform_observation"] = {"available": False, "observed_monotonic_ns": now}
                diagnostics.scan_map_pose = None
                if diagnostics.scan is not None:
                    measured = diagnostics.scan[0]
                    try:
                        scan_transform = tf_buffer.lookup_transform(GLOBAL_FRAME_ID, "base_link",
                            Time(nanoseconds=measured+ros_offset_ns))
                        p, q = scan_transform.transform.translation, scan_transform.transform.rotation
                        diagnostics.scan_map_pose = (measured, (p.x, p.y,
                            math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
                    except TransformException:
                        pass
                state["lifecycle_status"] = lifecycle.snapshot(now)
                state.update(observed_monotonic_ns=now, pending=sending is not None,
                    action_active=handle is not None, cancelling=cancelling,
                    mission_id=None if current is None else current[0]["mission_id"],
                    selected_goal=selected_goal, scan_measurement_ns=scan_ns,
                    odom_measurement_ns=odom_ns, tf_measurement_ns=tf_ns,
                    goal_provider=("nav2_costmap_coverage" if cruise.phase == "COVERAGE" else "ros2_explore_lite"),
                    frontier_status=frontier.status,
                    frontier_running=frontier.session is not None,
                    frontier_pid=None if frontier.process is None else frontier.process.pid,
                    frontier_goals=frontier.accepted, frontier_rejected=frontier.rejected)
                state["navigation_mode"] = None if current is None else current[0]["mode"]
                state["follow_target"] = (None if current is None or current[0]["mode"] != "FOLLOW_PERSON"
                    else None if perception.target is None else dict(
                        target_id=perception.target.track_id,
                        target_measurement_ns=perception.target.measurement_ns,
                        target_valid_until_ns=perception.target.valid_until_ns))
                if perception is not None:
                    state["person_tracking"] = edge_call("perception_snapshot", perception.snapshot,
                        include_fusion_sample=True)
                state["frontier_startup"] = frontier.startup_timing
                state["bridge_execution"] = dict(navigation_executor=dict(spin_timing),
                    edge_calls=edge_timing, status_writer=status_writer.snapshot())
                state.update(**cruise.snapshot())
                state["rc_recovery"] = recovery.snapshot()
                state["sensor_hold"] = sensor_hold.snapshot()
                state["action_kind"] = action_kind
                state["goal_checker_tolerances"] = applied_tolerances
                state["nav2_observation"] = edge_call("observation", diagnostics.snapshot, now,
                    scan_ns=scan_ns, odom_ns=odom_ns, tf_ns=tf_ns,
                    active=handle is not None and not cancelling,
                    robot_pose=robot_pose, state=state)
                encoded = edge_call("status_encode", json.dumps, state, allow_nan=False, sort_keys=True)+"\n"
                status_writer.publish(encoded)
                last_status_ns = now
    except BaseException as exc:
        state["bridge_execution"] = dict(navigation_executor=dict(spin_timing),
            edge_calls=edge_timing, status_writer=status_writer.snapshot())
        state.update(state="FAILED", error=f"{type(exc).__name__}:{exc}"[:256])
        state["lifecycle_status"] = lifecycle.snapshot(time.monotonic_ns())
        diagnostics.record_error(time.monotonic_ns(), "BRIDGE_FAILED", message=state["error"])
        raise
    finally:
        if handle is not None:
            handle.cancel_goal_async()
        if current is not None:
            reply("UNAVAILABLE")
        frontier.close()
        if perception is not None:
            perception.close()
        ingress.close()
        path.unlink(missing_ok=True)
        if state["state"] != "FAILED":
            state["state"] = "STOPPED"
        final_observed_ns = time.monotonic_ns()
        state["observed_monotonic_ns"] = final_observed_ns
        state["nav2_observation"] = diagnostics.snapshot(final_observed_ns,
            scan_ns=scan_ns, odom_ns=odom_ns, tf_ns=tf_ns, active=False,
            robot_pose=None, state=state)
        status_writer.publish(json.dumps(state, allow_nan=False, sort_keys=True)+"\n")
        if not status_writer.close():
            node.get_logger().error("Nav2 observation writer did not drain within 1s")
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True)
    parser.add_argument("--service", choices=("navigation", "following"), default="navigation")
    parser.add_argument("--status-path", required=True)
    parser.add_argument("--robot-geometry", required=True, type=json.loads)
    parser.add_argument("--controller-limits", required=True, type=json.loads)
    parser.add_argument("--behavior-tree", required=True)
    parser.add_argument("--frontier-executable", required=True)
    parser.add_argument("--frontier-params", required=True)
    parser.add_argument("--person-config", type=json.loads)
    parser.add_argument("--vision-socket")
    parser.add_argument("--vision-owner-python")
    parser.add_argument("--max-map-cells", type=int, default=250000)
    return run(parser.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
