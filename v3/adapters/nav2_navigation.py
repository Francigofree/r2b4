"""Small, nonblocking Nav2 transport; ROS and map/path payloads stay outside V3."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import socket

from v3.contracts import CommandMode, GLOBAL_FRAME_ID, LOCAL_FRAME_ID, TickContext, Waypoint
from v3.contracts.navigation import (
    Nav2NavigationInput, Nav2NavigationRequest, Nav2NavigationStatus, Nav2VelocityGuidance,
)

HEARTBEAT_MAX_AGE_NS = 350_000_000
COMMAND_TTL_NS = 200_000_000
# Processed ROS geometry includes scan acquisition, deskew and DDS latency.
# Direct LiDAR safety and MCU feedback keep their independent tighter gates.
SENSOR_MAX_AGE_NS = 600_000_000
MAX_PACKET_BYTES = 4096


def encode_packet(packet):
    payload = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
    if len(payload) > MAX_PACKET_BYTES:
        raise ValueError("Nav2 packet exceeds bound")
    return payload


def decode_packet(payload):
    if len(payload) > MAX_PACKET_BYTES:
        raise ValueError("Nav2 packet exceeds bound")
    packet = json.loads(payload, parse_constant=lambda _: (_ for _ in ()).throw(ValueError("nonfinite JSON")))
    if not isinstance(packet, dict):
        raise ValueError("Nav2 packet must be an object")
    return packet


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


def request_packet(request):
    return dict(operation="NAVIGATE", mission_id=request.mission_id, goal_id=request.goal_id,
        source_ns=request.context.monotonic_ns, source_tick_id=request.context.tick_id,
        frame_id=LOCAL_FRAME_ID if request.mode in (CommandMode.FOLLOW_PERSON, CommandMode.FACE_PERSON) else GLOBAL_FRAME_ID,
        mode=request.mode.value,
        goal=None if request.goal is None else [request.goal.x_m, request.goal.y_m, request.goal.yaw_rad],
        max_v_mps=request.max_v_mps, max_omega_rad_s=request.max_omega_rad_s,
        goal_tolerance_m=request.goal_tolerance_m, yaw_tolerance_rad=request.yaw_tolerance_rad,
        odom_generation=request.odom_generation, transform_revision=request.transform_revision,
        target_id=request.target_id, target_measurement_ns=request.target_measurement_ns,
        target_valid_until_ns=request.target_valid_until_ns)


def decode_guidance(packet):
    if packet.get("frame_id") != LOCAL_FRAME_ID:
        raise ValueError("Nav2 velocity frame mismatch")
    return Nav2VelocityGuidance(
        source_context=TickContext(packet["source_tick_id"], packet["source_ns"]),
        **{key: packet[key] for key in ("mission_id", "goal_id", "worker_generation",
            "command_sequence", "produced_ns", "valid_until_ns", "scan_measurement_ns",
            "odom_measurement_ns", "v_mps", "omega_rad_s", "odom_generation", "transform_revision")},
        status=Nav2NavigationStatus(packet["status"]),
        selected_goal=None if packet.get("selected_goal") is None else Waypoint(*packet["selected_goal"]),
        map_revision=packet.get("map_revision", 0), child_goal_id=packet.get("child_goal_id", 0),
        controlled_stop=packet.get("controlled_stop", False),
        target_id=packet.get("target_id"),
        target_measurement_ns=packet.get("target_measurement_ns"),
        target_valid_until_ns=packet.get("target_valid_until_ns"))


class Nav2NavigationClient:
    """One latest state, bounded drain, no waits, threads, ROS or map decoding."""

    def __init__(self, config: Nav2NavigationConfig, *, odometry_source_identity=None):
        self.config = config
        if odometry_source_identity is not None and (
                not isinstance(odometry_source_identity, tuple) or len(odometry_source_identity) != 2
                or any(type(v) is not int or v <= 0 for v in odometry_source_identity)
                or odometry_source_identity[0] >= 2**64 or odometry_source_identity[1] >= 2**32):
            raise ValueError("invalid navigation odometry producer identity")
        self._odometry_source_identity = odometry_source_identity
        self._channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self._channel.setblocking(False)
        self._channel.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * MAX_PACKET_BYTES)
        self._channel.bind(f"\0r2b4-navigation-{os.getpid()}-{id(self):x}")
        self._request = None
        self._last_sent_ns = -HEARTBEAT_MAX_AGE_NS
        self._guidance = None
        self._deferred = None
        self._error = None
        self._closed = False
        self._highwater = (-1, -1)

    def submit(self, request: Nav2NavigationRequest | None):
        previous, self._request = self._request, request
        # A moving goal updates the same native action. Its original target
        # lifetime remains in every request; it is not an action identity.
        dynamic = (previous is not None and request is not None
            and previous.mode is request.mode
            and request.mode in (CommandMode.FOLLOW_PERSON, CommandMode.FACE_PERSON))
        changed = (previous is None or request is None or
            (previous.mission_id, previous.goal_id, previous.odom_generation, None if dynamic else previous.goal,
             previous.mode, previous.max_v_mps, previous.max_omega_rad_s,
             previous.goal_tolerance_m, previous.yaw_tolerance_rad, previous.target_id)
            != (request.mission_id, request.goal_id, request.odom_generation, None if dynamic else request.goal,
                request.mode, request.max_v_mps, request.max_omega_rad_s,
                request.goal_tolerance_m, request.yaw_tolerance_rad, request.target_id))
        if changed:
            self._guidance = None
            self._deferred = None
            if previous is not None and request is not None and self._endpoint(previous) != self._endpoint(request):
                self._highwater = (-1, -1)
        if self._closed:
            return
        if previous is not None and (request is None or self._endpoint(previous) != self._endpoint(request)):
            self._send(dict(operation="CANCEL", mission_id=previous.mission_id,
                            goal_id=previous.goal_id), endpoint=self._endpoint(previous))
        if request is None:
            return
        now = request.context.monotonic_ns
        if changed or now-self._last_sent_ns >= int(self.config.heartbeat_period_s * 1e9):
            packet = request_packet(request)
            if request.mode in (CommandMode.FOLLOW_PERSON, CommandMode.FACE_PERSON):
                if self._odometry_source_identity is None:
                    self._error = "FOLLOW_ODOMETRY_SOURCE_UNAVAILABLE"
                    return
                packet.update(zip(("odom_source_session_id", "odom_source_pid"), self._odometry_source_identity))
            if self._send(packet, endpoint=self._endpoint(request)):
                self._last_sent_ns = now

    def _endpoint(self, request):
        return (self.config.following_socket_path if request is not None
            and request.mode in (CommandMode.FOLLOW_PERSON, CommandMode.FACE_PERSON) and self.config.following_socket_path
            else self.config.socket_path)

    def _send(self, packet, *, endpoint):
        try:
            self._channel.sendto(encode_packet(packet), endpoint)
            self._error = None
            return True
        except (OSError, ValueError) as exc:
            self._guidance = None
            self._deferred = None
            self._error = f"NAV2_TRANSPORT:{type(exc).__name__}"
            return False

    def poll(self, context: TickContext) -> Nav2NavigationInput:
        if self._deferred is not None and self._deferred.produced_ns <= context.monotonic_ns:
            self._guidance, self._deferred = self._deferred, None
        for _ in range(8):
            try:
                data, address = self._channel.recvfrom(MAX_PACKET_BYTES+1)
            except BlockingIOError:
                break
            except OSError as exc:
                self._guidance = None
                self._deferred = None
                self._error = f"NAV2_TRANSPORT:{type(exc).__name__}"
                break
            try:
                if self._request is None or address != self._endpoint(self._request):
                    # A late reply from the other owner cannot revoke this one.
                    continue
                guidance = decode_guidance(decode_packet(data))
                request = self._request
                if request is None or (guidance.mission_id, guidance.goal_id, guidance.odom_generation) != (
                        request.mission_id, request.goal_id, request.odom_generation):
                    continue
                if (guidance.source_context.tick_id >= context.tick_id
                        or guidance.source_context.tick_id > request.context.tick_id
                        or guidance.source_context.monotonic_ns > request.context.monotonic_ns
                        or guidance.transform_revision > request.transform_revision):
                    raise ValueError("Nav2 future lineage")
                if (guidance.worker_generation, guidance.command_sequence) <= self._highwater:
                    continue
                # recvfrom happens after the tick clock was closed. A valid
                # command produced in that interval belongs to a later tick,
                # not to the malformed-packet path. Keep one latest completion
                # without renewing either its measurement time or expiry.
                if guidance.produced_ns <= context.monotonic_ns:
                    self._guidance, self._deferred = guidance, None
                else:
                    self._deferred = guidance
                self._error = None
                self._highwater = (guidance.worker_generation, guidance.command_sequence)
            except (ValueError, KeyError, TypeError, OverflowError):
                self._guidance = None
                self._deferred = None
                self._error = "NAV2_INVALID_PACKET"
        if self._deferred is not None and self._deferred.produced_ns <= context.monotonic_ns:
            self._guidance, self._deferred = self._deferred, None
        return Nav2NavigationInput(context, self._guidance, self._error)

    def close(self):
        if not self._closed:
            self.submit(None)
            self._channel.close()
            self._closed = True
