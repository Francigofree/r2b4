"""Cached consumer of the independent native measurement/drive owner.

Socket reads, JSON and final-message encoding run in the edge collector.
Control only reads immutable snapshots and publishes its final decision.
"""
from __future__ import annotations

from dataclasses import replace
import fcntl
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import threading
import time

from r2b4_hardware.live_inputs import LiveDeviceSnapshot
from r2b4_orchestration.capability import SensorIntegritySnapshot, latest_state_snapshot
from r2b4_motion.contracts import DeviceHealth, DeviceHealthState, FinalActuation
from .peripheral_wire import (MAX_PACKET_BYTES, SCHEMA, decode_packet, encode_packet,
                              final_to_wire, snapshot_from_wire)

CRITICAL_DEVICE_IDS = ("WHEEL_ENCODERS", "BNO055_IMU", "RPLIDAR_C1")
PRODUCER_MAX_AGE_NS = 350_000_000


class NativePeripheralSource:
    def __init__(self, client, device_id):
        self.client, self.device_id = client, device_id

    def read(self, context):
        snapshot = self.client._latest.get(self.device_id)
        if snapshot is not None and snapshot.context.monotonic_ns > context.monotonic_ns:
            snapshot = self.client._previous.get(self.device_id)
        if self.client.closed or self.client.failed:
            return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                DeviceHealthState.FAILED, self.client.failure_reason or "NATIVE_PERIPHERAL_CLOSED"))
        if (snapshot is None
                or not 0 <= context.monotonic_ns-snapshot.context.monotonic_ns <= PRODUCER_MAX_AGE_NS):
            return LiveDeviceSnapshot(context, DeviceHealth(self.device_id,
                DeviceHealthState.DEGRADED, "NATIVE_PERIPHERAL_PENDING_OR_STALE"))
        return replace(snapshot, context=context)

    def capability_snapshot(self, observed_monotonic_ns):
        snapshot = self.client._latest.get(self.device_id)
        sample = None if snapshot is None or not snapshot.samples else min(
            snapshot.samples, key=lambda value: value.captured_monotonic_ns)
        return latest_state_snapshot(name={"WHEEL_ENCODERS": "encoder", "BNO055_IMU": "imu",
            "RPLIDAR_C1": "lidar", "LOCAL_ODOMETRY": "localization"}[self.device_id],
            observed_monotonic_ns=observed_monotonic_ns,
            source_sequence=None if sample is None else sample.sequence,
            source_monotonic_ns=None if sample is None else sample.captured_monotonic_ns,
            stale_after_ns=PRODUCER_MAX_AGE_NS, running=not self.client.closed,
            error=self.client.failure_reason,
            degraded=snapshot is not None and snapshot.health.state is not DeviceHealthState.OK)

    def integrity_snapshot(self):
        snapshot = self.client._latest.get(self.device_id)
        if snapshot is None or not snapshot.samples:
            return None
        sample = snapshot.samples[0]
        return SensorIntegritySnapshot(sample.sequence, sample.captured_monotonic_ns,
            snapshot.health.state is DeviceHealthState.OK,
            snapshot.health.state is DeviceHealthState.OK,
            measurement_rejection=snapshot.health.reason)

    def close(self):
        # A source is a view, not a second demand or lifetime owner.
        return None


def _connect(path, timeout_s):
    channel = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    channel.settimeout(timeout_s)
    try:
        channel.connect(str(path))
    except BaseException:
        channel.close()
        raise
    return channel


def connect_owner(root, *, timeout_s=35., launch=True):
    """Native interpreter and a concrete owner election, like camera ownership."""
    root = Path(root)
    path = root/"runtime/native_peripherals.sock"
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        return _connect(path, timeout_s)
    except (FileNotFoundError, ConnectionRefusedError):
        if not launch:
            raise
    with (path.parent/"native_peripherals.launch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            return _connect(path, timeout_s)
        except (FileNotFoundError, ConnectionRefusedError):
            pass
        env = dict(os.environ)
        env["PYTHONPATH"] = str(root)
        with (path.parent/"native_peripherals.log").open("ab") as log:
            process = subprocess.Popen([sys.executable, "-m", "r2b4_hardware.peripheral_owner",
                "--project-root", str(root)], cwd=root, env=env, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic()+timeout_s
        while time.monotonic() < deadline:
            try:
                return _connect(path, timeout_s)
            except (FileNotFoundError, ConnectionRefusedError):
                if process.poll() is not None:
                    raise RuntimeError("native peripheral owner exited; see runtime/native_peripherals.log")
                time.sleep(.02)
        raise TimeoutError("native peripheral owner startup timed out; see runtime/native_peripherals.log")


class NativePeripheralClient:
    """One measurement demand, with an optional exclusive canonical final port."""
    def __init__(self, root=None, *, motion=False, config_id=None, timeout_s=35.,
                 channel=None, launch=True, stream=True):
        if type(motion) is not bool or type(stream) is not bool:
            raise TypeError("native peripheral motion/stream demand must be bool")
        if motion and not stream:
            raise ValueError("motion requires the native measurement stream")
        self._closed = False
        self._error = None
        self._latest = {}
        self._previous = {}
        self._observed_ns = None
        self._pending_final = None
        # Serialize the tiny nonblocking IPC commit with a STOP revision.
        # Encoding, receive/decoding and all device I/O stay outside this lock.
        self._emission_lock = threading.Lock()
        self._revocation = 0
        self._sent_revocation = 0
        self._last_context = None
        self.motion = motion
        self._stop = threading.Event()
        self._channel = channel or connect_owner(root or Path(__file__).resolve().parents[1],
                                                timeout_s=timeout_s, launch=launch)
        self._channel.settimeout(timeout_s)
        try:
            self._channel.sendall(encode_packet(dict(operation="ATTACH", motion=motion, config_id=config_id, stream=stream)))
            reply = decode_packet(self._channel.recv(MAX_PACKET_BYTES+1))
            if reply.get("schema") != SCHEMA or reply.get("operation") != "ATTACHED":
                raise ValueError("native peripheral attach failed")
            if reply.get("stream", True) is not stream:
                raise ValueError("native peripheral stream demand was not acknowledged")
            self.generation = reply["generation"]
            self.config_id = reply["config_id"]
            if config_id is not None and config_id != self.config_id:
                raise ValueError("native peripheral configuration differs from consumer")
            device_ids = tuple(reply["device_ids"])
            if set(device_ids) != {*CRITICAL_DEVICE_IDS, "LOCAL_ODOMETRY"} or len(device_ids) != 4:
                raise ValueError("native peripheral source set differs from production")
            identity = reply.get("odometry_source_identity")
            self.slam_odometry_source_identity = None if identity is None else tuple(identity)
            self._source_map = {key: NativePeripheralSource(self, key) for key in device_ids}
            self.sources = tuple(self._source_map[key] for key in CRITICAL_DEVICE_IDS)
            self.auxiliary_sources = (self._source_map["LOCAL_ODOMETRY"],)
            self._channel.setblocking(False)
            self._collector = None
            if stream:
                self._collector = threading.Thread(target=self._collect, name="native-peripheral-client", daemon=True)
                self._collector.start()
        except BaseException:
            self._channel.close()
            raise

    @property
    def inputs(self):
        return self

    @property
    def encoder_source(self):
        return self.sources[0]

    @property
    def closed(self):
        return self._closed

    @property
    def failed(self):
        return self._error is not None

    @property
    def failure_reason(self):
        return self._error

    def owns_source(self, source):
        return self.motion and source is self.encoder_source

    def set_timing_observer(self, observer):
        return None

    def _accept(self, packet):
        if (packet.get("schema") != SCHEMA or packet.get("operation") != "STATE"
                or packet.get("generation") != self.generation):
            raise ValueError("native peripheral generation or operation changed")
        observed_ns = packet["observed_ns"]
        if (type(observed_ns) is not int or observed_ns < 0
                or self._observed_ns is not None and observed_ns <= self._observed_ns):
            raise ValueError("native peripheral observation time regressed")
        snapshots = tuple(snapshot_from_wire(value) for value in packet["snapshots"])
        if (len(snapshots) != 4 or {value.health.device_id for value in snapshots} != set(self._source_map)
                or any(value.context.monotonic_ns != observed_ns for value in snapshots)):
            raise ValueError("native peripheral snapshot closure differs from producer")
        self._previous = self._latest
        self._latest = {value.health.device_id: value for value in snapshots}
        self._observed_ns = observed_ns

    def _collect(self):
        try:
            while not self._stop.is_set():
                readable, _, _ = select.select([self._channel], [], [], .01)
                if readable:
                    # State is latest-only; bound bursts and discard superseded
                    # packets before decoding large scalar arrays.
                    pending = None
                    for _ in range(8):
                        try:
                            payload = self._channel.recv(MAX_PACKET_BYTES+1)
                        except BlockingIOError:
                            break
                        if not payload:
                            raise OSError("native peripheral owner disconnected")
                        pending = payload
                    if pending is not None:
                        self._accept(decode_packet(pending))
                revision = self._revocation
                pending = self._pending_final
                revoke_payload = (encode_packet(dict(operation="REVOKE", revision=revision))
                    if revision != self._sent_revocation else None)
                payload = None
                if pending is not None:
                    identity, command = pending
                    payload = encode_packet(dict(operation="FINAL", revision=identity,
                                                 final=final_to_wire(command)))
                with self._emission_lock:
                    if self._closed or revision != self._revocation:
                        continue
                    if revoke_payload is not None:
                        self._channel.send(revoke_payload)
                        self._sent_revocation = revision
                    if (payload is not None and identity == self._revocation
                            and pending is self._pending_final):
                        self._channel.send(payload)
                        self._pending_final = None
        except (OSError, ValueError, TypeError, KeyError) as exc:
            if not self._stop.is_set():
                self._error = f"NATIVE_PERIPHERAL_CONNECTION_ERROR:{type(exc).__name__}"
            # Closing the motion socket revokes queued permits in the owner.
            try:
                self._channel.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def write(self, command):
        if not isinstance(command, FinalActuation):
            raise TypeError("native drive requires FinalActuation")
        if not self.motion:
            raise PermissionError("measurement consumer has no final drive port")
        if command.enabled and (command.wheel_servo is None or command.wheel_servo.mcu_permit is None):
            raise ValueError("native final requires the original MCU permit")
        with self._emission_lock:
            if not command.enabled:
                self._revocation += 1
                self._pending_final = None
            if self.closed or self.failed:
                raise OSError(self.failure_reason or "native peripheral client closed")
            if self._last_context is not None and (
                    command.context.tick_id <= self._last_context.tick_id
                    or command.context.monotonic_ns <= self._last_context.monotonic_ns):
                raise ValueError("native final context must advance")
            self._last_context = command.context
            if command.enabled:
                self._pending_final = self._revocation, command

    def capability_snapshots(self, observed_monotonic_ns):
        return tuple(source.capability_snapshot(observed_monotonic_ns)
                     for source in self.sources+self.auxiliary_sources)

    def sensor_integrity_snapshots(self):
        return tuple(value for source in self.sources[:2]
                     if (value := source.integrity_snapshot()) is not None)

    def raw_lidar_snapshot(self):
        # Raw production scans already have their direct LiDAR/SLAM path.
        return None

    def close(self):
        with self._emission_lock:
            if self._closed:
                return
            self._closed = True
            self._revocation += 1
            self._pending_final = None
            self._stop.set()
        try:
            self._channel.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        if self._collector is not None:
            self._collector.join(timeout=1.)
        self._channel.close()
        if self._collector is not None and self._collector.is_alive():
            raise RuntimeError("native peripheral collector did not stop")
