"""Independent native measurement producer and sole final drive handoff.

The existing Pico, BNO055, LiDAR and robot_localization implementations retain
their algorithms and local recovery. Their data flow no longer needs a control
tick: wheel/IMU feed the estimator, whose original local poses feed deskew/SLAM.
Only a connected, exclusive motion consumer can submit a final safety decision.
Losing that consumer revokes permits; measurement consumers keep acquiring.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import replace
import fcntl
import math
import os
from pathlib import Path
import selectors
import signal
import socket
import struct
import time
import uuid

from r2b4_hardware.live_inputs import LiveDeviceSnapshot
from r2b4_hardware.native_lidar_port import TimedPoseReference
from r2b4_hardware.robot_localization import sensor_packet
from r2b4_motion.contracts import DataField, DeviceHealth, DeviceHealthState, TickContext
from .peripheral_wire import (MAX_PACKET_BYTES, SCHEMA, decode_packet, encode_packet,
                              final_from_wire, snapshot_to_wire)


def socket_path(root):
    return Path(root) / "runtime/native_peripherals.sock"


class LocalPoseHistory:
    """Original estimator poses for the existing LiDAR deskew lookup."""
    def __init__(self, capacity=128, maximum_gap_ns=100_000_000):
        self.poses = deque(maxlen=capacity)
        self.maximum_gap_ns = maximum_gap_ns

    def publish(self, pose):
        if not isinstance(pose, TimedPoseReference):
            raise TypeError("local pose history requires TimedPoseReference")
        if self.poses:
            old = self.poses[-1]
            if pose.generation != old.generation:
                self.poses.clear()
            elif pose.monotonic_ns <= old.monotonic_ns:
                if pose == old:
                    return
                raise ValueError("local odometry time regressed or was rewritten")
        self.poses.append(pose)

    def __call__(self, measured_ns):
        poses = tuple(self.poses)
        for index, after in enumerate(poses):
            if after.monotonic_ns == measured_ns:
                return after
            if after.monotonic_ns > measured_ns:
                if index == 0:
                    return None
                before = poses[index-1]
                gap = after.monotonic_ns-before.monotonic_ns
                if gap > self.maximum_gap_ns or after.generation != before.generation:
                    return None
                fraction = (measured_ns-before.monotonic_ns)/gap
                yaw = before.yaw_rad+fraction*math.atan2(
                    math.sin(after.yaw_rad-before.yaw_rad), math.cos(after.yaw_rad-before.yaw_rad))
                return TimedPoseReference(measured_ns,
                    before.x_m+fraction*(after.x_m-before.x_m),
                    before.y_m+fraction*(after.y_m-before.y_m),
                    math.atan2(math.sin(yaw), math.cos(yaw)), generation=after.generation,
                    local_translation_valid=before.local_translation_valid and after.local_translation_valid,
                    heading_valid=before.heading_valid and after.heading_valid)
        return None


class NativeMeasurementPipeline:
    """Continuous producer loop, with no CommandGateway or Motion Core owner."""
    def __init__(self, sources, localization, lidar_port, drive, *, pose_history=None,
                 maximum_age_ns=350_000_000, close_inputs=None, config_id=None):
        self.sources = tuple(sources)
        self.localization = localization
        self.lidar_port, self.drive = lidar_port, drive
        self.pose_history = pose_history or LocalPoseHistory()
        self.maximum_age_ns = maximum_age_ns
        self.close_inputs = close_inputs
        self.config_id = config_id
        self.latest = ()
        self.sequence = 0
        self._sent = {}
        self._last_pose = None
        self.closed = False
        self.error = None

    def poll(self, now_ns):
        context = TickContext(self.sequence, now_ns)
        self.sequence += 1
        snapshots = []
        for source in self.sources:
            try:
                snapshot = source.read(context)
                if not isinstance(snapshot, LiveDeviceSnapshot):
                    raise TypeError("native source returned an untyped snapshot")
                # Nav2/person consumers receive geometry from the LiDAR's
                # existing direct ROS path. Control needs directional safety
                # and closed pose evidence, never the point array.
                if any(sample.kind == "lidar_local_points" for sample in snapshot.samples):
                    snapshot = replace(snapshot, samples=tuple(sample for sample in snapshot.samples
                                                               if sample.kind != "lidar_local_points"))
            except Exception as exc:
                snapshot = LiveDeviceSnapshot(context, DeviceHealth(source.device_id,
                    DeviceHealthState.FAILED, f"NATIVE_SOURCE_ERROR:{type(exc).__name__}"))
            snapshots.append(snapshot)
            packet = sensor_packet(snapshot)
            if packet is not None:
                identity = packet["sequence"], packet["measurement_ns"]
                if identity != self._sent.get(source.device_id) and self.localization.send(packet):
                    self._sent[source.device_id] = identity
        try:
            local = self.localization.read(context)
            if local.samples:
                # The physical odometry epoch belongs to this estimator, not
                # to a control tick counter or an attached Motion Core.
                samples = []
                for sample in local.samples:
                    values = {field.key: field.value for field in sample.values}
                    generation = int(values["owner_generation"])
                    if generation < 0 or generation >= 2**63 or "odometry_generation" in values:
                        raise ValueError("invalid independent odometry generation")
                    samples.append(replace(sample, values=sample.values+
                                           (DataField("odometry_generation", generation),)))
                local = replace(local, samples=tuple(samples))
            snapshots.append(local)
            if local.health.state is DeviceHealthState.OK and local.samples:
                sample = local.samples[0]
                values = {field.key: field.value for field in sample.values}
                measured_ns = values["estimate_monotonic_ns"]
                generation = int(values["owner_generation"])
                if (values.get("frame_id") != "R2B4_ODOM_LOCAL"
                        or values.get("child_frame_id") != "base_link"
                        or not 0 <= now_ns-sample.captured_monotonic_ns <= self.maximum_age_ns
                        or not sample.captured_monotonic_ns <= measured_ns <= now_ns):
                    raise ValueError("unqualified original local odometry")
                identity = generation, sample.sequence, measured_ns
                if identity != self._last_pose:
                    pose = TimedPoseReference(measured_ns, values["x_m"], values["y_m"],
                        values["yaw_rad"], generation=generation,
                        local_translation_valid=True, heading_valid=True)
                    self.pose_history.publish(pose)
                    self.lidar_port.publish_local_odometry(pose, sample.sequence)
                    self._last_pose = identity
        except Exception as exc:
            self.error = f"LOCALIZATION_PIPELINE_ERROR:{type(exc).__name__}"
            snapshots = [item for item in snapshots if item.health.device_id != "LOCAL_ODOMETRY"]
            snapshots.append(LiveDeviceSnapshot(context, DeviceHealth("LOCAL_ODOMETRY",
                DeviceHealthState.FAILED, self.error)))
        self.latest = tuple(snapshots)
        return self.latest

    @property
    def odometry_source_identity(self):
        return getattr(self.lidar_port, "slam_odometry_source_identity", None)

    def revoke_motion(self):
        self.drive.revoke_motion()

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.revoke_motion()
        try:
            self.localization.close()
        finally:
            try:
                if self.close_inputs is not None:
                    self.close_inputs()
            finally:
                self.drive.close()


def open_native_pipeline(root):
    """Close active config once and reuse the validated physical owners."""
    from functools import partial
    import smbus2
    from r2b4_orchestration.config import ConfigResolver
    from r2b4_hardware.bno055_imu import NativeBno055ImuBackend
    from r2b4_hardware.live_imu import NativeImuSource
    from r2b4_hardware.latest_lidar import NativeLatestLidarBackend
    from r2b4_hardware.live_lidar import NativeLidarSource
    from r2b4_hardware.pico_drive_config import runtime_drive_config
    from r2b4_hardware.pico_drive_process import PicoDriveProcess
    from r2b4_hardware.process_imu_device import ProcessBno055Device
    from r2b4_hardware.process_lidar_port import open_process_lidar_port
    from r2b4_hardware.robot_localization import RobotLocalizationSource
    from r2b4_hardware.pico_config import PicoDriveConfig
    root = Path(root)
    resolved = ConfigResolver.for_project(root).resolve()
    if resolved.lidar.global_backend == "slam_toolbox":
        from tools.slam_toolbox import _paths, _selection, with_initial_map_pose
        selected = _selection(_paths(root))
        if selected is not None:
            resolved = with_initial_map_pose(resolved, selected["initial_pose"])
    runtime = resolved.runtime
    config = runtime.sensor_inputs
    estimation = runtime.composition.live_control.control.estimation
    provider = runtime.composition.motor_output
    if not isinstance(provider, PicoDriveConfig) or estimation.local_provider != "robot_localization":
        raise ValueError("independent native pipeline requires Pico and robot_localization")
    affinity = resolved.affinity
    drive = imu = lidar = localization = None
    slam_lease = None
    def release_slam():
        nonlocal slam_lease
        if slam_lease is not None:
            from tools import slam_toolbox
            lease, slam_lease = slam_lease, None
            slam_toolbox.release(root, lease)
    history = LocalPoseHistory(capacity=resolved.edges.pose_history_capacity)
    try:
        if resolved.lidar.global_backend == "slam_toolbox":
            from tools import slam_toolbox
            # LiDAR is the consumer of the scan/odometry bridge. A Core-free
            # person/measurement demand must have this same direct data path.
            slam_lease = slam_toolbox.acquire(root)
        drive = PicoDriveProcess(provider, config.inputs,
            runtime_drive_config(runtime, revision=provider.config_revision, timing=provider.timing))
        imu = ProcessBno055Device(config.imu_device, open_bus=smbus2.SMBus,
            process_config=resolved.edges.imu_process,
            worker_cpus=affinity.imu_cpus if affinity.enabled else None,
            strict_affinity=affinity.strict if affinity.enabled else False)
        lidar = open_process_lidar_port(resolved.lidar, history,
            process_config=resolved.edges.lidar_process,
            worker_cpus=affinity.lidar_owner_cpus if affinity.enabled else None,
            matcher_cpus=affinity.lidar_matcher_cpus if affinity.enabled else None,
            strict_affinity=affinity.strict if affinity.enabled else False,
            control_minimum_range_m=config.inputs.lidar_source.local_perception_min_range_m,
            control_maximum_range_m=config.inputs.lidar_source.local_perception_max_range_m,
            control_maximum_points=config.inputs.lidar_source.local_perception_max_points)
        localization = RobotLocalizationSource(estimation, project_root=root)
        sources = (drive.encoder_source,
            NativeImuSource(NativeBno055ImuBackend(imu, config.inputs.imu_backend), config.inputs.imu_source),
            NativeLidarSource(NativeLatestLidarBackend(lidar, config.inputs.lidar_backend), config.inputs.lidar_source))
        def close_inputs():
            try:
                lidar.stop()
            finally:
                try:
                    imu.close()
                finally:
                    release_slam()
        return NativeMeasurementPipeline(sources, localization, lidar, drive,
            pose_history=history, maximum_age_ns=estimation.max_measurement_age_ns,
            close_inputs=close_inputs, config_id=resolved.snapshot_id)
    except BaseException:
        for close in (getattr(localization, "close", None), getattr(lidar, "stop", None),
                      getattr(imu, "close", None), getattr(drive, "close", None)):
            if close is not None:
                try:
                    close()
                except Exception:
                    pass
        release_slam()
        raise


class NativePeripheralServer:
    """Concrete demand set around the independent measurement pipeline."""
    def __init__(self, path, pipeline, *, idle_grace_s=1., manual=False):
        self.path = Path(path)
        self.pipeline = pipeline
        self.generation = uuid.uuid4().hex
        self.selector = selectors.DefaultSelector()
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.listener.setblocking(False)
        self.listener.bind(str(self.path))
        os.chmod(self.path, 0o600)
        self.listener.listen(8)
        self.selector.register(self.listener, selectors.EVENT_READ)
        self.clients = {}
        self._peers = {}
        self.motion_client = None
        self.manual = manual
        self.idle_grace_s = idle_grace_s
        self.idle_since = time.monotonic()
        self.closed = False
        self.dropped = 0

    def _drop(self, channel):
        if channel is self.motion_client:
            self.pipeline.revoke_motion()
            self.motion_client = None
        self.clients.pop(channel, None)
        self._peers.pop(channel, None)
        self.selector.unregister(channel)
        channel.close()

    def _packet(self, channel, value):
        client = self.clients[channel]
        operation = value.get("operation")
        if client is None:
            if operation != "ATTACH" or type(value.get("motion")) is not bool:
                raise ValueError("peripheral client must attach")
            if value.get("config_id") is not None and value["config_id"] != self.pipeline.config_id:
                raise ValueError("peripheral configuration differs from consumer")
            motion = value["motion"]
            stream = value.get("stream", True)
            if type(stream) is not bool or motion and not stream:
                raise ValueError("motion requires a measurement stream; demand-only consumers cannot drive")
            if motion and self.motion_client is not None:
                raise RuntimeError("native motion consumer already attached")
            if motion:
                self.pipeline.revoke_motion()
                self.motion_client = channel
            self.clients[channel] = {"motion": motion, "stream": stream, "revision": 0}
            channel.send(encode_packet(dict(schema=SCHEMA, operation="ATTACHED", generation=self.generation,
                config_id=self.pipeline.config_id,
                stream=stream,
                device_ids=[source.device_id for source in self.pipeline.sources]+["LOCAL_ODOMETRY"],
                odometry_source_identity=self.pipeline.odometry_source_identity)))
            return
        if operation == "DETACH":
            self._drop(channel)
        elif operation == "REVOKE" and channel is self.motion_client:
            revision = value.get("revision")
            if type(revision) is not int or revision <= client["revision"]:
                raise ValueError("motion revocation must advance")
            client["revision"] = revision
            self.pipeline.revoke_motion()
        elif operation == "FINAL" and channel is self.motion_client:
            if value.get("revision") != client["revision"]:
                return  # Retired work cannot cross a STOP or detached consumer.
            command = final_from_wire(value["final"])
            target = command.wheel_servo
            if command.enabled and (target is None or time.monotonic_ns() >= target.valid_until_ns):
                self.pipeline.revoke_motion()
                return
            self.pipeline.drive.write(command)
        else:
            raise ValueError("peripheral operation is unavailable to this consumer")

    def step(self, now_ns=None):
        from tools.ros_service_demand import _process_start
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        for channel, (pid, started) in tuple(self._peers.items()):
            if _process_start(pid) != started:
                self._drop(channel)
        for key, _ in self.selector.select(timeout=0):
            channel = key.fileobj
            if channel is self.listener:
                for _ in range(8):
                    try:
                        channel, _ = self.listener.accept()
                    except BlockingIOError:
                        break
                    pid, uid, _ = struct.unpack("3i", channel.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                    started = _process_start(pid)
                    if uid != os.getuid() or len(self.clients) >= 32 or started is None:
                        channel.close()
                        continue
                    channel.setblocking(False)
                    self.clients[channel] = None
                    self._peers[channel] = pid, started
                    self.selector.register(channel, selectors.EVENT_READ)
            else:
                try:
                    for _ in range(8):
                        try:
                            payload = channel.recv(MAX_PACKET_BYTES+1)
                        except BlockingIOError:
                            break
                        if not payload:
                            self._drop(channel)
                            break
                        self._packet(channel, decode_packet(payload))
                        if channel not in self.clients:
                            break
                except (OSError, ValueError, TypeError, KeyError, RuntimeError):
                    if channel in self.clients:
                        self._drop(channel)
        snapshots = self.pipeline.poll(now_ns)
        payload = encode_packet(dict(schema=SCHEMA, operation="STATE", generation=self.generation,
            observed_ns=now_ns, snapshots=[snapshot_to_wire(item) for item in snapshots],
            error=self.pipeline.error, dropped=self.dropped))
        for channel, client in tuple(self.clients.items()):
            if client is not None and client["stream"]:
                try:
                    channel.send(payload)
                except BlockingIOError:
                    self.dropped += 1
                except OSError:
                    self._drop(channel)
        if self.clients or self.manual:
            self.idle_since = time.monotonic()
        return time.monotonic()-self.idle_since < self.idle_grace_s

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            for channel in tuple(self.clients):
                self._drop(channel)
            self.pipeline.close()
        finally:
            self.selector.close()
            self.listener.close()
            self.path.unlink(missing_ok=True)


def run(root, *, manual=False):
    root = Path(root)
    path = socket_path(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    with (path.parent/"native_peripherals.owner.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        path.unlink(missing_ok=True)
        pipeline = open_native_pipeline(root)
        server = None
        stopped = False
        def stop(*_):
            nonlocal stopped
            stopped = True
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        try:
            server = NativePeripheralServer(path, pipeline, manual=manual, idle_grace_s=3.)
            deadline = time.monotonic_ns()
            while not stopped and server.step():
                deadline += 20_000_000
                now = time.monotonic_ns()
                if deadline <= now:
                    deadline = now+20_000_000
                time.sleep((deadline-now)/1e9)
        finally:
            if server is not None:
                server.close()
            else:
                pipeline.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--manual", action="store_true", help="keep measurement demand until SIGTERM")
    args = parser.parse_args()
    run(args.project_root, manual=args.manual)


if __name__ == "__main__":
    main()
