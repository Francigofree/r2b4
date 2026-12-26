"""The measurement pipeline survives a missing or detached motion consumer."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import threading
import time

import pytest

from r2b4_hardware.peripheral_client import NativePeripheralClient
from r2b4_hardware.peripheral_owner import LocalPoseHistory, NativeMeasurementPipeline, NativePeripheralServer
from r2b4_hardware.peripheral_wire import (decode_packet, encode_packet, final_from_wire,
    final_to_wire, snapshot_from_wire, snapshot_to_wire)
from r2b4_motion.contracts import (DataField, DeviceHealth, DeviceHealthState, DeviceSample,
    FinalActuation, MotionValidity, SafetyDecision, TickContext, WheelServoTarget)
from r2b4_motion.contracts.mcu import McuActuatorPermit
from v3.adapters.live_inputs import LiveDeviceSnapshot
from v3.adapters.native_lidar_port import TimedPoseReference


class Source:
    def __init__(self, device_id, kind):
        self.device_id, self.kind = device_id, kind
        self.sequence = 0
        self.fixed = None

    def read(self, context):
        self.sequence += 1
        measured_ns = context.monotonic_ns-10_000_000 if self.fixed is None else self.fixed
        revision = self.sequence if self.fixed is None else 1
        fields = {"left_mps": .1, "right_mps": .1, "omega_rad_s": 0.,
                  "yaw_rad": 0., "confidence": 1., "trust": 1.}
        return LiveDeviceSnapshot(context, DeviceHealth(self.device_id, DeviceHealthState.OK),
            (DeviceSample(self.device_id, self.kind, revision, measured_ns,
                          tuple(DataField(key, value) for key, value in fields.items())),))


class Localizer:
    def __init__(self):
        self.sent = []
        self.closed = False
        self.sequence = 0

    def send(self, packet):
        self.sent.append(packet)
        return True

    def read(self, context):
        self.sequence += 1
        values = dict(estimate_monotonic_ns=context.monotonic_ns-5_000_000,
            wheel_measurement_ns=context.monotonic_ns-10_000_000,
            imu_measurement_ns=context.monotonic_ns-10_000_000,
            owner_generation="7", frame_id="R2B4_ODOM_LOCAL", child_frame_id="base_link",
            x_m=self.sequence/100., y_m=0., yaw_rad=0., v_mps=.1, omega_rad_s=0.,
            **{f"cov_{r}_{c}": .0001 if r == c else 0. for r in range(5) for c in range(5)})
        return LiveDeviceSnapshot(context, DeviceHealth("LOCAL_ODOMETRY", DeviceHealthState.OK),
            (DeviceSample("LOCAL_ODOMETRY", "local_odometry", self.sequence,
                context.monotonic_ns-10_000_000,
                tuple(DataField(key, value) for key, value in values.items())),))

    def close(self):
        self.closed = True


class Drive:
    def __init__(self):
        self.revocations = 0
        self.enabled = False
        self.closed = False
        self.writes = []

    def revoke_motion(self):
        self.revocations += 1
        self.enabled = False

    def write(self, final):
        self.writes.append(final)
        self.enabled = final.enabled

    def close(self):
        self.closed = True


class Lidar:
    slam_odometry_source_identity = (17, 18)
    def __init__(self):
        self.poses = []

    def publish_local_odometry(self, pose, sequence):
        self.poses.append((pose, sequence))


def pipeline():
    return NativeMeasurementPipeline((Source("WHEEL_ENCODERS", "wheel_velocity"),
        Source("BNO055_IMU", "ekf_heading"), Source("RPLIDAR_C1", "lidar_health")),
        Localizer(), Lidar(), Drive(), config_id="native-config")


def eventually(predicate, timeout_s=2.):
    deadline = time.monotonic()+timeout_s
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(.005)
    raise AssertionError("independent peripheral condition did not become true")


def final(tick=0):
    context = TickContext(tick, time.monotonic_ns())
    validity = MotionValidity(context, context.monotonic_ns+500_000_000, "R2B4_ODOM_LOCAL", "test")
    target = WheelServoTarget(.1, .1, context.monotonic_ns, validity.valid_until_ns,
        validity, mcu_permit=McuActuatorPermit(1, 2, 3, 1, 0))
    return FinalActuation(context, None, None, True, SafetyDecision.ALLOW,
                          "CLEAR", wheel_servo=target)


def test_demand_only_consumer_keeps_producers_without_unused_stream_or_motor_right(service):
    import select
    root, pipe, server = service
    demand = NativePeripheralClient(root, motion=False, stream=False, launch=False)
    motion = NativePeripheralClient(root, motion=True, launch=False)
    try:
        eventually(lambda: bool(motion._latest))
        sequence = pipe.sequence
        eventually(lambda: pipe.sequence > sequence+3)
        # A demand-only connection receives no STATE packets. The independent
        # motion consumer retains its original stream and final authority.
        assert not select.select([demand._channel], [], [], 0)[0]
        assert demand._latest == {} and demand._collector is None
        with pytest.raises(PermissionError):
            demand.write(final())
        motion.close()
        eventually(lambda: server.motion_client is None)
        sequence = pipe.sequence
        eventually(lambda: pipe.sequence > sequence+3)
        assert not pipe.closed and len(server.clients) == 1
    finally:
        demand.close()
        motion.close()
    with pytest.raises(ValueError, match="requires"):
        NativePeripheralClient(root, motion=True, stream=False, launch=False)


def test_native_snapshot_projection_preserves_exact_wire_and_does_not_alias_containers():
    from dataclasses import asdict
    pipe = pipeline()
    for snapshot in pipe.poll(time.monotonic_ns()):
        wire = snapshot_to_wire(snapshot)
        assert encode_packet(wire) == encode_packet(asdict(snapshot))
        assert snapshot_from_wire(decode_packet(encode_packet(wire))) == snapshot
        if wire["samples"]:
            wire["samples"][0]["values"][0]["value"] = 999
            assert snapshot.samples[0].values[0].value != 999


def test_stop_serializes_with_final_transport_commit_and_retires_pending(service):
    root, pipe, server = service
    client = NativePeripheralClient(root, motion=True, launch=False)
    entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
    initial_revocations = pipe.drive.revocations
    sent = []

    class PausedSocket:
        def __init__(self, channel):
            self.channel = channel

        def __getattr__(self, key):
            return getattr(self.channel, key)

        def send(self, payload):
            packet = decode_packet(payload)
            if packet["operation"] == "FINAL":
                entered.set()
                assert release.wait(2)
            result = self.channel.send(payload)
            sent.append((packet["operation"], time.monotonic_ns()))
            return result

    client._channel = PausedSocket(client._channel)
    command = final()
    stop = FinalActuation(TickContext(1, command.context.monotonic_ns+1),
        0., 0., False, SafetyDecision.STOP, "CLEAR", "COMMAND_STOP")
    stop_returned = []

    def request_stop():
        client.write(stop)
        stop_returned.append(time.monotonic_ns())
        stopped.set()

    thread = threading.Thread(target=request_stop)
    try:
        client.write(command)
        assert entered.wait(2)
        thread.start()
        # This deliberately paused syscall is already committing the older
        # command. STOP must linearize after it, then retire everything else.
        assert not stopped.wait(.02)
        release.set()
        assert stopped.wait(2)
        eventually(lambda: any(operation == "REVOKE" for operation, _ in sent))
        eventually(lambda: pipe.drive.revocations > initial_revocations)
        assert not pipe.drive.enabled
        assert all(stamp < stop_returned[0] for operation, stamp in sent if operation == "FINAL")
        assert client._pending_final is None
        assert len(pipe.drive.writes) <= 1
    finally:
        release.set()
        if thread.ident is not None:
            thread.join(2)
        client.close()


@pytest.fixture
def service(tmp_path):
    (tmp_path/"runtime").mkdir()
    pipe = pipeline()
    server = NativePeripheralServer(tmp_path/"runtime/native_peripherals.sock", pipe,
                                    idle_grace_s=2., manual=True)
    stopped = threading.Event()
    errors = []
    def loop():
        try:
            while not stopped.is_set():
                server.step()
                time.sleep(.01)
        except BaseException as exc:
            errors.append(exc)
    thread = threading.Thread(target=loop)
    thread.start()
    yield tmp_path, pipe, server
    stopped.set()
    thread.join(2)
    server.close()
    assert not thread.is_alive()
    assert not errors


def test_native_data_feed_and_pose_publication_need_no_motion_core():
    pipe = pipeline()
    for source in pipe.sources[:2]:
        source.fixed = 1_000_000_000
    first = pipe.poll(1_020_000_000)
    second = pipe.poll(1_040_000_000)
    assert len(pipe.localization.sent) == 2  # once per original wheel/IMU event
    assert {packet["measurement_ns"] for packet in pipe.localization.sent} == {1_000_000_000}
    assert pipe.lidar_port.poses[-1][0].monotonic_ns == 1_035_000_000
    assert pipe.lidar_port.poses[-1][0].generation == 7
    assert len(pipe.lidar_port.poses) == 2
    assert first[0].samples[0].captured_monotonic_ns == second[0].samples[0].captured_monotonic_ns
    assert pipe.drive.writes == [] and pipe.drive.revocations == 0
    assert pipe.pose_history(1_025_000_000).monotonic_ns == 1_025_000_000
    assert pipe.pose_history(1_050_000_000) is None  # never extrapolate from a heartbeat
    pipe.close()



@pytest.mark.parametrize("startup_failure", [False, True])
def test_native_lidar_owns_slam_demand_without_core_and_releases_on_failure(monkeypatch, startup_failure):
    from types import SimpleNamespace
    from rig import ROOT, resolved_config
    from tools import slam_toolbox
    from v3.config import ConfigResolver
    from r2b4_hardware.peripheral_owner import open_native_pipeline
    from r2b4_hardware import (pico_drive_process, process_imu_device, process_lidar_port,
        robot_localization, bno055_imu, latest_lidar, live_imu, live_lidar)
    events = []
    monkeypatch.setattr(ConfigResolver, "for_project", classmethod(lambda cls, root:
        SimpleNamespace(resolve=resolved_config)))
    monkeypatch.setattr(slam_toolbox, "_selection", lambda paths: None)
    monkeypatch.setattr(slam_toolbox, "acquire", lambda root: events.append("acquire") or "lease")
    monkeypatch.setattr(slam_toolbox, "release", lambda root, lease: events.append(("release", lease)))

    class NativeDrive(Drive):
        def __init__(self, *args, **kwargs):
            super().__init__()
            events.append("drive")
            self.encoder_source = Source("WHEEL_ENCODERS", "wheel_velocity")

    class NativeImu:
        def __init__(self, *args, **kwargs): pass
        def close(self): events.append("imu_close")

    class NativeLidar(Lidar):
        def stop(self): events.append("lidar_stop")

    def open_lidar(*args, **kwargs):
        if startup_failure:
            raise RuntimeError("test lidar startup failure")
        return NativeLidar()

    monkeypatch.setattr(pico_drive_process, "PicoDriveProcess", NativeDrive)
    monkeypatch.setattr(process_imu_device, "ProcessBno055Device", NativeImu)
    monkeypatch.setattr(process_lidar_port, "open_process_lidar_port", open_lidar)
    monkeypatch.setattr(robot_localization, "RobotLocalizationSource", lambda *a, **k: Localizer())
    monkeypatch.setattr(bno055_imu, "NativeBno055ImuBackend", lambda *a: None)
    monkeypatch.setattr(latest_lidar, "NativeLatestLidarBackend", lambda *a: None)
    monkeypatch.setattr(live_imu, "NativeImuSource", lambda *a: Source("BNO055_IMU", "ekf_heading"))
    monkeypatch.setattr(live_lidar, "NativeLidarSource", lambda *a: Source("RPLIDAR_C1", "lidar_health"))
    if startup_failure:
        with pytest.raises(RuntimeError, match="test lidar startup failure"):
            open_native_pipeline(ROOT)
    else:
        opened = open_native_pipeline(ROOT)
        opened.close()
        opened.close()
        assert events.index("lidar_stop") < events.index(("release", "lease"))
    assert events.index("acquire") < events.index("drive")
    assert events.count(("release", "lease")) == 1


def test_cold_measurement_then_core_attach_detach_keeps_measurement_and_estimator(service):
    root, pipe, _ = service
    observer = NativePeripheralClient(root, motion=False, config_id="native-config", launch=False)
    motion = None
    try:
        eventually(lambda: observer._latest.get("LOCAL_ODOMETRY"))
        first = observer._latest["WHEEL_ENCODERS"].samples[0]
        assert pipe.drive.writes == []
        with pytest.raises(PermissionError):
            observer.write(final())
        motion = NativePeripheralClient(root, motion=True, config_id="native-config", launch=False)
        eventually(lambda: motion._latest.get("WHEEL_ENCODERS"))
        motion.write(final())
        eventually(lambda: pipe.drive.enabled)
        revocations = pipe.drive.revocations
        motion.close()
        motion = None
        eventually(lambda: pipe.drive.revocations > revocations)
        assert pipe.drive.enabled is False
        eventually(lambda: observer._latest["WHEEL_ENCODERS"].samples[0].sequence > first.sequence+5)
        assert not pipe.closed and not pipe.localization.closed and not pipe.drive.closed
        assert observer.slam_odometry_source_identity == (17, 18)
        assert len(pipe.lidar_port.poses) > 5
        # A fresh consumer has its own tick sequence and no old pending permit.
        motion = NativePeripheralClient(root, motion=True, config_id="native-config", launch=False)
        motion.write(final(tick=0))
        eventually(lambda: pipe.drive.enabled)
    finally:
        if motion is not None:
            motion.close()
        observer.close()


def test_actual_resident_composition_accepts_paired_remote_sources_and_commits_idle_safety(service):
    from rig import resolved_config
    from v3.adapters.fake_edges import FakeCommandGateway
    from v3.composition.resident_physical_control import ResidentPhysicalControlComposition
    from v3.composition.resident_live_control import ResidentLiveControlComposition
    root, pipe, _ = service
    client = NativePeripheralClient(root, motion=True, launch=False)
    config = resolved_config().runtime.composition
    control = None
    try:
        eventually(lambda: len(client._latest) == 4)
        with pytest.raises(ValueError, match="share one motion client"):
            ResidentLiveControlComposition(*client.sources, FakeCommandGateway(), Drive(),
                config.live_control, auxiliary_sources=client.auxiliary_sources)
        control = ResidentPhysicalControlComposition(*client.sources, FakeCommandGateway(), client,
            config, auxiliary_sources=client.auxiliary_sources)
        result, record = control.tick_execution(TickContext(0, time.monotonic_ns()))
        assert result.trace.fault_layer is None
        assert not result.final_actuation.enabled
        assert result.final_actuation.left_output == result.final_actuation.right_output == 0.
        assert "L4" not in {item.layer for item in result.trace.layers}
        assert record.inputs.raw_devices.samples
    finally:
        if control is not None:
            control._live_control.close()
        client.close()


def test_dead_motion_process_revokes_output_while_measurement_consumer_survives(service):
    root, pipe, server = service
    observer = NativePeripheralClient(root, motion=False, launch=False)
    script = ("import sys,time; from r2b4_hardware.peripheral_client import NativePeripheralClient; "
              "c=NativePeripheralClient(sys.argv[1],motion=True,launch=False); "
              "print('ready',flush=True); time.sleep(20)")
    child = subprocess.Popen([sys.executable, "-c", script, str(root)], stdout=subprocess.PIPE,
                             stderr=subprocess.PIPE, text=True)
    try:
        assert child.stdout.readline().strip() == "ready"
        eventually(lambda: server.motion_client is not None)
        before = pipe.sequence
        revoked = pipe.drive.revocations
        child.kill()
        child.wait(timeout=2)
        eventually(lambda: server.motion_client is None)
        assert pipe.drive.revocations > revoked and not pipe.drive.enabled
        eventually(lambda: pipe.sequence > before+5)
        assert not observer.failed and not pipe.localization.closed
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=2)
        observer.close()


def test_wire_preserves_original_samples_and_final_lease_and_rejects_bad_packets():
    pipe = pipeline()
    sample = pipe.poll(1_020_000_000)[0]
    decoded = snapshot_from_wire(decode_packet(encode_packet(snapshot_to_wire(sample))))
    assert decoded == sample
    command = final()
    restored = final_from_wire(decode_packet(encode_packet(final_to_wire(command))))
    assert restored == command
    assert restored.wheel_servo.valid_until_ns == command.wheel_servo.valid_until_ns
    with pytest.raises(ValueError):
        decode_packet(b'{"operation":"STATE","operation":"FINAL"}')
    with pytest.raises(ValueError):
        decode_packet(b'{"measurement_ns":NaN}')


def test_local_pose_history_keeps_generations_and_rejects_rewrites():
    history = LocalPoseHistory(maximum_gap_ns=100)
    first = TimedPoseReference(100, 0., 0., 3., generation=1,
                              local_translation_valid=True, heading_valid=True)
    history.publish(first)
    history.publish(replace(first, monotonic_ns=200, yaw_rad=-3.))
    assert abs(history(150).yaw_rad) == pytest.approx(3.141592653589793)
    with pytest.raises(ValueError):
        history.publish(replace(first, monotonic_ns=200, x_m=1.))
    history.publish(replace(first, monotonic_ns=250, generation=2))
    assert history(200) is None
    assert history(250).generation == 2


@pytest.mark.parametrize("runtime_failure", [False, True])
def test_production_resident_attaches_independent_inputs_without_tick_sensor_feed(service, monkeypatch, runtime_failure):
    from types import SimpleNamespace
    from rig import resolved_config
    import r2b4_hardware.peripheral_client as edge
    import v3_hardware_runtime as hardware
    root, pipe, server = service
    resolved = resolved_config()
    pipe.config_id = resolved.snapshot_id
    attached = []
    def attach(_root, **kwargs):
        value = NativePeripheralClient(root, launch=False, **kwargs)
        attached.append(value)
        return value
    def forbidden(*args, **kwargs):
        raise AssertionError("resident must not construct or own the native sensor devices")
    observed = []
    expected_report = object()
    def run_owned(inputs, gateway, writer, config, **kwargs):
        assert inputs is writer is attached[0]
        assert kwargs["localization_source"] is None
        assert len(inputs.sources) == 3 and inputs.auxiliary_sources[0].device_id == "LOCAL_ODOMETRY"
        eventually(lambda: inputs._latest.get("LOCAL_ODOMETRY"))
        kwargs["tick_observer"](expected_report)
        assert len(pipe.lidar_port.poses) > 0
        if runtime_failure:
            raise RuntimeError("CONTROL_FAILURE_WITH_CLEAN_RELEASE")
        return expected_report
    class Navigation:
        def __init__(self, _config, *, odometry_source_identity):
            assert odometry_source_identity == (17, 18)
        def close(self):
            pass
    monkeypatch.setattr(edge, "NativePeripheralClient", attach)
    monkeypatch.setattr(hardware, "NativeHardwareSensorOwner", forbidden)
    monkeypatch.setattr(hardware, "run_owned_resident_physical_control", run_owned)
    monkeypatch.setattr(hardware, "Nav2NavigationClient", Navigation)
    released = []
    def run():
        return hardware.run_native_hardware_resident_control(None, forbidden, forbidden,
            SimpleNamespace(snapshot=lambda: None), None, resolved.runtime,
            approval=hardware.RESIDENT_PHYSICAL_RUN_APPROVAL, stop_requested=lambda: False,
            runtime_edges=resolved.edges, peripheral_config_id=resolved.snapshot_id,
            tick_observer=observed.append, resource_release_observer=lambda: released.append(True))
    if runtime_failure:
        with pytest.raises(RuntimeError, match="CONTROL_FAILURE_WITH_CLEAN_RELEASE"):
            run()
    else:
        assert run() is expected_report
    assert observed == [expected_report] and released == [True]
    assert attached[0].closed and not pipe.closed and not pipe.localization.closed
    eventually(lambda: server.motion_client is None)
