"""Bounded native sensor/ROS odometry edge, with no motor capability.

Only acquisition workers call the socket methods. The control process closes
the resulting immutable DeviceSample through its existing L0/L2 boundary.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from r2b4_hardware.live_inputs import LiveDeviceSnapshot
from r2b4_orchestration.capability import latest_state_snapshot
from r2b4_motion.contracts import DataField, DeviceHealth, DeviceHealthState, DeviceSample

MAX_PACKET_BYTES = 8192
DEVICE_ID = "LOCAL_ODOMETRY"


def sensor_packet(snapshot):
    """Retain qualified scalar measurements; no MCU payload or output authority."""
    if snapshot.health.state is not DeviceHealthState.OK:
        return None
    sample = next((s for s in snapshot.samples if s.kind in {"wheel_velocity", "ekf_heading"}), None)
    if sample is None:
        return None
    values = {v.key: v.value for v in sample.values}
    if values.get("measurement_timing_valid", True) is not True or values.get("measurement_stale", False):
        return None
    names = ("left_mps", "right_mps", "trust", "rejection_code", "counter_generation",
             "raw_left_distance_m", "raw_right_distance_m", "yaw_rad", "omega_rad_s",
             "confidence", "omega_confidence")
    compact = {key: values[key] for key in names if key in values}
    mcu = sample.mcu_wheel
    if mcu is not None:
        compact.update(left_uncertainty_mps=mcu.left_uncertainty_um_s/1e6,
                       right_uncertainty_mps=mcu.right_uncertainty_um_s/1e6,
                       velocity_valid=mcu.left_velocity_valid and mcu.right_velocity_valid,
                       capture_us=mcu.capture_us,
                       left_step_m=mcu.left_step_pm/1e12, right_step_m=mcu.right_step_pm/1e12,
                       counter_identity=f"{mcu.boot_id}:{mcu.session_id}")
    return {"kind": sample.kind, "sequence": sample.sequence,
            "measurement_ns": sample.captured_monotonic_ns, "values": compact}


class _SensorFeed:
    def __init__(self, source, owner):
        self.source, self.owner = source, owner
        self.device_id = source.device_id
        self.last = None

    def read(self, context):
        snapshot = self.source.read(context)
        packet = sensor_packet(snapshot)
        if packet is not None:
            identity = (packet["sequence"], packet["measurement_ns"])
            if identity != self.last and self.owner.send(packet):
                self.last = identity
        return snapshot


class RobotLocalizationSource:
    """One external estimator per resident lifetime; loss never selects fallback."""
    device_id = DEVICE_ID

    def __init__(self, config, *, project_root=None, domain_id=74):
        from tools.slam_toolbox import _ros_environment
        root = Path(project_root or Path(__file__).resolve().parents[1])
        work = root / "tmp"
        work.mkdir(exist_ok=True)
        self.directory = Path(tempfile.mkdtemp(prefix="robot_localization_", dir=work))
        self.path = self.directory / "host.sock"
        self.input_path = self.directory / "ros.sock"
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.socket.bind(str(self.path))
        self.latest = None
        self.closed = False
        self.error = None
        self.dropped = 0
        self.received = 0
        self.generation = time.monotonic_ns()
        self.maximum_age_ns = config.max_measurement_age_ns
        self.log_path = self.directory / "owner.log"
        self.process = None
        try:
            prefix = root / "runtime/deps/nav2-planner"
            executable = prefix / "lib/robot_localization/ekf_node"
            if not executable.is_file():
                raise RuntimeError("install the pinned ROS robot_localization dependency first")
            version = ET.parse(prefix / "share/robot_localization/package.xml").findtext("version")
            if version != "3.8.3":
                raise RuntimeError(f"robot_localization version must match the validated 3.8.3 pin, got {version}")
            env = _ros_environment(root, prefix)
            env["ROS_DOMAIN_ID"] = str(domain_id)
            env["ROS_LOG_DIR"] = str(self.directory / "ros_logs")
            with self.log_path.open("wb") as log:
                self.process = subprocess.Popen([
                    str(prefix / "bin/python"), "-m", "r2b4_hardware.robot_localization_bridge",
                    "--socket", str(self.input_path), "--reply", str(self.path),
                    "--generation", str(self.generation), "--params", str(root / "conf/robot_localization.yaml"),
                    "--max-age-ns", str(config.max_measurement_age_ns),
                    "--velocity-variance", str(config.velocity_measurement_variance),
                    "--omega-variance", str(config.omega_measurement_variance),
                    "--minimum-trust", str(config.quality.minimum_sensor_trust),
                ], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+10
            while not self.input_path.exists():
                if self.process.poll() is not None:
                    raise RuntimeError(f"localization owner exited; see {self.log_path}")
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"localization owner startup timed out; see {self.log_path}")
                time.sleep(.02)
        except BaseException:
            self.close()
            raise

    def wrap_sources(self, sources):
        return tuple(_SensorFeed(source, self) if source.device_id in {"WHEEL_ENCODERS", "BNO055_IMU"}
                     else source for source in sources)

    def send(self, packet):
        try:
            payload = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
            if len(payload) > MAX_PACKET_BYTES:
                raise ValueError("localization sensor packet too large")
            self.socket.sendto(payload, str(self.input_path))
            return True
        except (BlockingIOError, FileNotFoundError, ConnectionRefusedError):
            self.dropped += 1
            return False

    def read(self, context):
        if self.process.poll() is not None:
            self.error = "LOCALIZATION_PROCESS_EXITED"
            self.latest = None
        else:
            try:
                for _ in range(4):
                    payload = self.socket.recv(MAX_PACKET_BYTES+1)
                    if len(payload) > MAX_PACKET_BYTES:
                        raise ValueError("localization output packet too large")
                    data = json.loads(payload)
                    if data.pop("owner_generation") != self.generation:
                        raise ValueError("localization owner generation mismatch")
                    sequence, measured = data.pop("sequence"), data.pop("measurement_ns")
                    sample = DeviceSample(DEVICE_ID, "local_odometry", sequence, measured,
                        tuple(DataField(k, v) for k, v in data.items()) +
                        (DataField("owner_generation", str(self.generation)),))
                    if self.latest is not None and (sequence <= self.latest.sequence
                            or measured < self.latest.captured_monotonic_ns):
                        raise ValueError("localization output regressed")
                    self.latest = sample
                    self.received += 1
            except BlockingIOError:
                pass
            except (ValueError, KeyError, TypeError) as exc:
                self.error = f"LOCALIZATION_INVALID_OUTPUT:{type(exc).__name__}"
                self.latest = None
        sample = self.latest
        valid = self.error is None and sample is not None and (
            0 <= context.monotonic_ns-sample.captured_monotonic_ns <= self.maximum_age_ns)
        health = DeviceHealth(DEVICE_ID, DeviceHealthState.OK if valid else DeviceHealthState.DEGRADED,
                              None if valid else self.error or "LOCALIZATION_PENDING_OR_STALE")
        return LiveDeviceSnapshot(context, health, (sample,) if valid else ())

    def capability_snapshot(self, observed_monotonic_ns):
        sample = self.latest
        return latest_state_snapshot(name="localization",
            observed_monotonic_ns=observed_monotonic_ns,
            source_sequence=None if sample is None else sample.sequence,
            source_monotonic_ns=None if sample is None else sample.captured_monotonic_ns,
            stale_after_ns=self.maximum_age_ns, running=not self.closed, error=self.error)

    def close(self):
        if self.closed:
            return
        self.closed = True
        process = self.process
        if process is not None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
        self.socket.close()
        self.path.unlink(missing_ok=True)
