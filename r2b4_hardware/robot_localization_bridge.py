"""ROS-only wheel/IMU ingress and robot_localization output adapter.

Run with the isolated ROS Python. No command, GPIO or motor imports belong here.
"""
from __future__ import annotations

import argparse
from collections import deque
from functools import partial
import json
import hashlib
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

from r2b4_hardware.robot_localization import MAX_PACKET_BYTES
from r2b4_motion.contracts.localization import LOCAL_FRAME_ID


def output_packet(message, *, offset_ns, generation, sequence, wheel_ns, imu_ns):
    """ROS covariance blocks and original source times, never callback time."""
    if message.header.frame_id != LOCAL_FRAME_ID or message.child_frame_id != "base_link":
        raise ValueError("unexpected ROS odometry frames")
    q = message.pose.pose.orientation
    norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
    if not math.isfinite(norm) or abs(norm-1) > .001:
        raise ValueError("invalid ROS odometry quaternion")
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    estimate_ns = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec-offset_ns
    if not 0 <= max(wheel_ns, imu_ns) <= estimate_ns:
        raise ValueError("ROS estimate predates its claimed sensor lineage")
    covariance = [[0.0]*5 for _ in range(5)]
    indices = (0, 1, 5)
    for r, source_r in enumerate(indices):
        for c, source_c in enumerate(indices):
            covariance[r][c] = message.pose.covariance[source_r*6+source_c]
    for r, source_r in enumerate((0, 5), 3):
        for c, source_c in enumerate((0, 5), 3):
            covariance[r][c] = message.twist.covariance[source_r*6+source_c]
    # Odometry has no pose/twist cross block. Zero here means unreported,
    # rather than independent; the L3 map adapter uses a conservative bound.
    values = dict(owner_generation=generation, sequence=sequence,
        measurement_ns=min(estimate_ns, wheel_ns, imu_ns),
        wheel_measurement_ns=wheel_ns, imu_measurement_ns=imu_ns,
        estimate_monotonic_ns=estimate_ns, frame_id=LOCAL_FRAME_ID, child_frame_id="base_link",
        x_m=message.pose.pose.position.x, y_m=message.pose.pose.position.y, yaw_rad=yaw,
        v_mps=message.twist.twist.linear.x, omega_rad_s=message.twist.twist.angular.z)
    for r in range(5):
        for c in range(5):
            value = covariance[r][c]
            if not math.isfinite(value) or (r == c and value <= 0):
                raise ValueError("invalid ROS odometry covariance")
            if abs(value-covariance[c][r]) > 1e-8:
                raise ValueError("asymmetric ROS odometry covariance")
            values[f"cov_{r}_{c}"] = value
    return values


def run(args):
    import rclpy
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tools.slam_toolbox import _terminate_with_parent

    # Wall-clock translations are fixed for this lifetime. A clock step stops
    # this owner instead of silently shifting old physical measurement times.
    offset_ns = time.time_ns()-time.monotonic_ns()
    prefix = Path(os.environ["CONDA_PREFIX"])
    parameters_sha256 = hashlib.sha256(Path(args.params).read_bytes()).hexdigest()
    stopped = False
    def stop(*_):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    _terminate_with_parent(os.getppid())
    child = None
    connection = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    connection.setblocking(False)
    # This process owns SIGINT/SIGTERM and orderly child cleanup itself.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("r2b4_localization_bridge")
    wheel_publisher = node.create_publisher(TwistWithCovarianceStamped, "/r2b4/localization/wheel_twist", 2)
    imu_publisher = node.create_publisher(Imu, "/r2b4/localization/imu", 2)
    histories = {"wheel_velocity": deque(maxlen=32), "ekf_heading": deque(maxlen=32)}
    last = {}
    wheel_anchor = None
    sequence = 0
    last_estimate_ns = -1
    def stamp(message, measured_ns):
        ns = measured_ns+offset_ns
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        message.header.frame_id = "base_link"
    def output(message):
        nonlocal sequence, last_estimate_ns
        now = time.monotonic_ns()
        estimate_ns = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec-offset_ns
        if estimate_ns <= last_estimate_ns or not 0 <= now-estimate_ns <= args.max_age_ns:
            return
        times = [max((t for t in history if t <= estimate_ns), default=-1)
                 for history in histories.values()]
        if min(times) < 0 or now-min(times) > args.max_age_ns:
            return
        packet = output_packet(message, offset_ns=offset_ns, generation=args.generation,
                               sequence=sequence+1, wheel_ns=times[0], imu_ns=times[1])
        packet.update(provider_version="3.8.3", parameters_sha256=parameters_sha256)
        payload = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
        if len(payload) > MAX_PACKET_BYTES:
            raise ValueError("ROS odometry output exceeds its bound")
        try:
            connection.sendto(payload, args.reply)
        except BlockingIOError:
            return
        sequence += 1
        last_estimate_ns = estimate_ns
    node.create_subscription(Odometry, "/r2b4/localization/filtered", output, 2)
    # Keep the node registered while this bridge owns it. The convenience
    # rclpy.spin_once(node) removes it after every turn, invalidating the ROS
    # wait set even when no new measurement or callback arrived.
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        child = subprocess.Popen([str(prefix / "lib/robot_localization/ekf_node"),
            "--ros-args", "-r", "__node:=r2b4_local_ekf", "--params-file", args.params,
            "-r", "odometry/filtered:=/r2b4/localization/filtered"],
            preexec_fn=partial(_terminate_with_parent, os.getpid()))
        connection.bind(args.socket)
        while not stopped:
            if child.poll() is not None:
                raise RuntimeError(f"robot_localization ekf_node exited: {child.returncode}")
            if abs((time.time_ns()-time.monotonic_ns())-offset_ns) > 20_000_000:
                raise RuntimeError("ROS wall clock stepped relative to monotonic measurement time")
            # Latest per physical source; old bursts cannot build a ROS backlog.
            pending = {}
            for _ in range(8):
                try:
                    payload = connection.recv(MAX_PACKET_BYTES+1)
                except BlockingIOError:
                    break
                if len(payload) > MAX_PACKET_BYTES:
                    raise ValueError("sensor packet exceeds its bound")
                packet = json.loads(payload)
                pending[packet["kind"]] = packet
            now = time.monotonic_ns()
            for kind, packet in pending.items():
                if kind not in histories:
                    raise ValueError("unexpected sensor kind")
                measured_ns, revision, values = packet["measurement_ns"], packet["sequence"], packet["values"]
                if not 0 <= now-measured_ns <= args.max_age_ns:
                    continue
                if kind in last and (revision <= last[kind][0] or measured_ns <= last[kind][1]):
                    continue
                if kind == "wheel_velocity":
                    identity = (values.get("counter_identity"), values.get("counter_generation"))
                    if kind in last and identity != last[kind][2]:
                        raise RuntimeError("wheel counter generation changed; new estimator session required")
                    # Pico's low-speed scalar can be unqualified while signed
                    # counts remain valid. Convert that measured displacement
                    # interval to body vx; this is a kinematic adapter, not a
                    # second pose integrator or velocity filter. STOP/ARM does
                    # not reset the count reference.
                    if all(key in values for key in ("raw_left_distance_m", "raw_right_distance_m")):
                        previous, wheel_anchor = wheel_anchor, (measured_ns, values)
                        if previous is None:
                            last[kind] = revision, measured_ns, identity
                            continue
                        old_ns, old_values = previous
                        elapsed_ns = measured_ns-old_ns
                        if not 0 < elapsed_ns <= args.max_age_ns:
                            last[kind] = revision, measured_ns, identity
                            continue
                        dt = (values["capture_us"]-old_values["capture_us"])/1e6 if "capture_us" in values else elapsed_ns/1e9
                        if not 0 < dt <= args.max_age_ns/1e9:
                            raise ValueError("invalid wheel count interval")
                        velocity = sum(values[key]-old_values[key] for key in (
                            "raw_left_distance_m", "raw_right_distance_m"))/(2*dt)
                        measured_ns = old_ns+elapsed_ns//2
                        uncertainty = sum(values.get(key, 0.)**2 for key in (
                            "left_step_m", "right_step_m"))/(4*dt*dt)
                    else:
                        if values.get("velocity_valid", True) is not True or values.get("trust", 0) < args.minimum_trust:
                            continue
                        velocity = (values["left_mps"]+values["right_mps"])/2
                        uncertainty = (values.get("left_uncertainty_mps", 0)**2+
                                       values.get("right_uncertainty_mps", 0)**2)/4
                    message = TwistWithCovarianceStamped()
                    stamp(message, measured_ns)
                    message.twist.twist.linear.x = velocity
                    message.twist.covariance[0] = max(args.velocity_variance, uncertainty)
                    message.twist.covariance[7] = args.velocity_variance
                    wheel_publisher.publish(message)
                else:
                    trust = values.get("omega_confidence", values.get("confidence", 0))
                    if trust < args.minimum_trust:
                        continue
                    identity = None
                    message = Imu()
                    stamp(message, measured_ns)
                    message.orientation_covariance[0] = -1.0
                    message.linear_acceleration_covariance[0] = -1.0
                    message.angular_velocity.z = float(values["omega_rad_s"])
                    message.angular_velocity_covariance[8] = args.omega_variance/trust
                    imu_publisher.publish(message)
                histories[kind].append(measured_ns)
                last[kind] = revision, measured_ns, identity
            # Physical inputs and filtered odometry are 50 Hz. Poll the
            # non-ROS input at least twice per source period while allowing
            # ROS callbacks to wake us immediately. A 500 Hz idle wait-set
            # rebuild spent acquisition CPU without producing newer data.
            executor.spin_once(timeout_sec=.01)
    finally:
        if child is not None:
            child.terminate()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=2)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        connection.close()
        Path(args.socket).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("socket", "reply", "params"):
        parser.add_argument("--"+name, required=True)
    for name in ("generation", "max-age-ns"):
        parser.add_argument("--"+name, type=int, required=True)
    for name in ("velocity-variance", "omega-variance", "minimum-trust"):
        parser.add_argument("--"+name, type=float, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
