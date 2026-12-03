"""SDK provider through production LiDAR edges, with finite offline inputs."""
from dataclasses import replace
import builtins
import json
import queue
import shutil
import threading
from types import SimpleNamespace

import pytest

from rig import ROOT, resolved_config
from v3.adapters.fake_edges import FakeHal
from v3.adapters.latest_lidar import LatestLidarBackendConfig, NativeLatestLidarBackend
from v3.adapters.live_lidar import NativeLidarConfig, NativeLidarSource
from v3.adapters.native_lidar_port import NativeLidarPort
from v3.adapters.process_lidar_port import _wire_raw, _wire_control_raw, _unwire_raw
from v3.adapters.rplidar_c1 import RplidarPoint, RplidarScan
from v3.adapters.slamtec_lidar import SDK_REF, SDK_ADAPTATION
from v3.capture_encoding import encode_raw_lidar_snapshot, encode_value
from v3.config import ConfigResolver, ResolvedRobotConfig
from v3.contracts import (
    ActuatorRequest, DeviceHealthState, LifecycleState, MotionValidity,
    SafetyDecision, TickContext, WheelServoTarget,
)
from v3.layers.l12_safety_final import FinalSafetyGate
from v3.replay import _decode_production_value


START, MID, END, NOW = 2_000_000_000, 2_050_000_000, 2_100_000_000, 2_110_000_000
MODES = ({"id": 0, "name": "Standard", "sample_duration_us": 200.,
          "maximum_distance_m": 12., "answer_type": 0x81},)


def _config(*, backend="slam_toolbox"):
    config = resolved_config().lidar
    return replace(config, global_backend=backend, driver=replace(config.driver,
        provider="slamtec_sdk", sdk_library_path="runtime/deps/slamtec/libr2b4_slamtec.so",
        port="/dev/serial/by-id/offline-c1-fixture"))


def _scan():
    # Range=0/quality=0 are original returns, never free space. The acquisition
    # order deliberately differs from angle order and exceeds geometry range.
    return RplidarScan(17, END, START, END, MID,
        (RplidarPoint(270., .5, 63), RplidarPoint(0., 0., 0),
         RplidarPoint(90., 13., 1), RplidarPoint(180., .8, 20)),
        time_source="SDK_HOST_ESTIMATE", timestamp_uncertainty_ns=None,
        sdk_first_sample_us=START // 1000, sample_duration_us=200.,
        sdk_ref=SDK_REF, generation=3)


def _native_owner(*, backend="slam_toolbox"):
    config, scan = _config(backend=backend), _scan()
    state = SimpleNamespace(now=NOW, connected=True, pose_reads=0)
    class Driver:
        def start(self):
            raise AssertionError("offline pump must not start a device")
        def stop(self): pass
        def get_latest_scan(self): return scan
        def get_runtime_status(self):
            return dict(running=True, connected=state.connected, last_error="",
                sdk_ref=SDK_REF, sdk_abi_version=2, sdk_adaptation=SDK_ADAPTATION,
                time_source="SDK_HOST_ESTIMATE", timestamp_uncertainty_ns=None,
                native_timestamp_support=False, loss_accounting="SDK_INTERNAL_LOSS_UNOBSERVABLE",
                model=0x41, firmware_version=0x11d, hardware_version=1,
                serial_number="0405060708090a0b0c0d0e0f10111213", health_status=0,
                supported_modes=MODES, scan_mode="Standard", scan_mode_id=0,
                sample_duration_us=200., generation=3)
    def pose_provider(_timestamp):
        state.pose_reads += 1
        raise AssertionError("unbounded acquisition time must not request a matcher pose")
    port = NativeLidarPort(config, pose_provider, driver=Driver(), monotonic_ns=lambda: state.now)
    # Exercise the exact production pump. No owner thread/process/device starts.
    port._running = True
    port._input_queue, port._result_queue = queue.Queue(1), queue.Queue(1)
    port._process = SimpleNamespace(is_alive=lambda: True)
    port.poll_once_for_test()
    return port, state, scan


def test_explicit_sdk_provider_factory_never_constructs_python_serial_owner(monkeypatch):
    import v3.adapters.native_lidar_port as owner
    import v3.adapters.slamtec_lidar as sdk
    created = []
    class SdkDriver:
        def __init__(self, config, *, source_sequence_base):
            self.config, self.sequence_base = config, source_sequence_base
            created.append(self)
    class Port:
        def __init__(self, config, _provider, *, driver, **kwargs):
            self.config, self.driver, self.kwargs = config, driver, kwargs
        def start(self): return True
        def stop(self): raise AssertionError("successful factory must not close its owner")
    def forbidden(*_args, **_kwargs):
        raise AssertionError("SDK selection must not construct/open a Python serial owner")
    monkeypatch.setattr(sdk, "SlamtecRplidarC1", SdkDriver)
    monkeypatch.setattr(owner, "NativeRplidarC1", forbidden)
    monkeypatch.setattr(owner, "NativeLidarPort", Port)
    config = _config()
    port = owner.open_native_lidar_port(config, lambda _: None, forbidden, source_sequence_base=900)
    assert len(created) == 1 and port.driver is created[0]
    assert port.driver.config is config.driver and port.driver.sequence_base == 900
    assert port.kwargs["source_sequence_base"] == 900


@pytest.mark.parametrize("allowance", [None, 20_000_000, "default"])
def test_four_file_config_capture_replay_roundtrip_selects_one_sdk_owner(tmp_path, monkeypatch, allowance):
    import v3.adapters.native_lidar_port as owner
    import v3.adapters.slamtec_lidar as sdk
    files = tuple(tmp_path / name for name in ("hardver.json", "fizika.json", "speed_map.json", "vezerles.json"))
    for path in files:
        shutil.copyfile(ROOT / "conf" / path.name, path)
    hardware, control = json.loads(files[0].read_text()), json.loads(files[3].read_text())
    hardware["lidar"].update(port="/dev/serial/by-id/offline-c1-fixture", baudrate=460800)
    control["lidar_driver"].update(provider="slamtec_sdk", scan_mode="Standard",
        sdk_library_path="runtime/deps/slamtec/libr2b4_slamtec.so",
        sdk_timestamp_uncertainty_ns=allowance)
    if allowance == "default":
        control["lidar_driver"].pop("sdk_timestamp_uncertainty_ns")
    control["lidar_runtime"]["maximum_deskew_uncertainty_ns"] = 400_000
    files[0].write_text(json.dumps(hardware))
    files[3].write_text(json.dumps(control))
    resolved = ConfigResolver(*files).resolve()
    policy = resolved.runtime.composition.live_control.control.lidar_safety.directional_policy
    assert policy is not None and policy == resolved.lidar.directional_policy
    closed = _decode_production_value(json.loads(json.dumps(encode_value(resolved))),
        ResolvedRobotConfig, "capture.resolved_robot_config")
    assert closed == resolved
    assert closed.lidar.maximum_deskew_uncertainty_ns == 400_000
    assert closed.lidar.driver.sdk_timestamp_uncertainty_ns == (
        20_000_000 if allowance == "default" else allowance)
    created = []
    class SdkDriver:
        def __init__(self, config, *, source_sequence_base):
            created.append((config, source_sequence_base))
    class Port:
        def __init__(self, config, _provider, *, driver, **_kwargs):
            self.config, self.driver = config, driver
        def start(self): return True
        def stop(self): raise AssertionError("successful SDK factory must retain its owner")
    def forbidden(*_args, **_kwargs):
        raise AssertionError("replayed SDK config must not select/open a Python serial owner")
    monkeypatch.setattr(sdk, "SlamtecRplidarC1", SdkDriver)
    monkeypatch.setattr(owner, "NativeRplidarC1", forbidden)
    monkeypatch.setattr(owner, "NativeLidarPort", Port)
    selected = owner.open_native_lidar_port(closed.lidar, lambda _: None, forbidden, source_sequence_base=123)
    assert len(created) == 1 and created[0] == (closed.lidar.driver, 123)
    assert isinstance(selected.driver, SdkDriver)
    assert selected.config.driver.port == hardware["lidar"]["port"]
    assert selected.config.driver.baudrate == hardware["lidar"]["baudrate"]
    assert selected.config.driver.provider == "slamtec_sdk"
    assert selected.config.driver.scan_mode == "Standard"
    assert selected.config.driver.sdk_library_path == control["lidar_driver"]["sdk_library_path"]


@pytest.mark.parametrize("runtime", ["fresh", "stale", "disconnected"])
def test_raw_timing_error_survives_runtime_health_refresh_without_matcher_submission(runtime):
    port, state, scan = _native_owner()
    if runtime == "stale":
        state.now = MID + int(port.config.driver.stale_timeout_s * 1e9) + 1
    elif runtime == "disconnected":
        state.connected = False
    expected_runtime_health = {"fresh": "OK", "stale": "STALE", "disconnected": "ERROR"}[runtime]
    assert port._physical_health() == expected_runtime_health
    assert port.get_runtime_status()["health"] == expected_runtime_health
    raw = port.get_raw_scan_snapshot()
    assert raw.health == "ERROR"
    assert raw.summary["measurement_timing_valid"] is False
    assert raw.raw_scan is scan.points
    assert [(p.angle_deg, p.distance_m, p.quality) for p in raw.raw_scan] == [
        (270., .5, 63), (0., 0., 0), (90., 13., 1), (180., .8, 20)]
    assert raw.measurement_monotonic_ns == MID and raw.observed_monotonic_ns == state.now
    assert port._input_queue.empty() and state.pose_reads == 0
    assert port.get_matcher_result() is None and port.get_relative_result() is None
    assert port.get_runtime_status()["last_matcher_reason"] == "SCAN_TIME_UNBOUNDED"
    assert port.get_raw_scan_snapshot(after_revision=raw.raw_scan_id) is None


def test_sdk_provenance_survives_full_raw_capture_but_control_metadata_is_bounded():
    port, _, scan = _native_owner()
    raw = port.get_raw_scan_snapshot()
    full = _wire_raw(raw)
    restored = _unwire_raw(full)
    capture = encode_raw_lidar_snapshot(restored, point_limit=100)
    assert capture["points"] == [[p.angle_deg, p.distance_m, p.quality] for p in scan.points]
    assert capture["point_received_monotonic_ns"] == [None] * len(scan.points)
    assert capture["source_point_count"] == len(scan.points) and capture["points_truncated"] is False
    for summary in (restored.summary, capture["summary"]):
        assert summary["sdk_ref"] == SDK_REF and summary["sdk_abi_version"] == 2
        assert summary["sdk_adaptation"] == SDK_ADAPTATION
        metadata = summary["driver_metadata"]
        assert metadata["serial_number"] == "0405060708090a0b0c0d0e0f10111213"
        assert metadata["sdk_ref"] == SDK_REF and metadata["sdk_abi_version"] == 2
        assert metadata["sdk_adaptation"] == SDK_ADAPTATION
        assert metadata["supported_modes"][0] == MODES[0]
    compact = _wire_control_raw(raw, minimum_range_m=.08, maximum_range_m=6., maximum_points=2)
    assert len(compact[6]) <= 2 and "driver_metadata" not in compact[7]
    evidence = compact[7]["lidar_safety_evidence"]
    assert len(evidence.sectors) == 4 and evidence == raw.summary["lidar_safety_evidence"]
    assert all(value is None or isinstance(value, (str, bool, int, float))
               for key, value in compact[7].items() if key != "lidar_safety_evidence")
    for key in ("sdk_ref", "sdk_abi_version", "sdk_adaptation", "scan_generation",
                "measurement_timing_valid", "time_source", "sdk_first_sample_us"):
        assert compact[7][key] == raw.summary[key]


@pytest.mark.parametrize("servo", [False, True])
@pytest.mark.parametrize("critical_health", [False, True])
def test_unbounded_sdk_measurement_reaches_native_source_and_canonical_l12_as_stop(servo, critical_health):
    port, _, _ = _native_owner()
    safety = resolved_config().runtime.composition.live_control.control.lidar_safety
    backend = NativeLatestLidarBackend(port, LatestLidarBackendConfig(maximum_result_age_ns=250_000_000))
    context = TickContext(50, NOW)
    source = NativeLidarSource(backend, NativeLidarConfig(safety.device_id, .18, 250_000_000))
    snapshot = source.read(context)
    assert snapshot.health.state is DeviceHealthState.FAILED
    assert snapshot.health.reason.startswith("LIDAR_TIMING_INVALID")
    assert not any(s.kind in {"lidar_safety_clearance", "lidar_local_points", "lidar_pose"}
                   for s in snapshot.samples)
    writer = FakeHal()
    gate = FinalSafetyGate(writer, safety,
        critical_device_ids=frozenset({safety.device_id}) if critical_health else None,
        servo_targets=servo)
    validity = MotionValidity(context, NOW + 100_000_000, "ROBOT_BASE", "LOCAL")
    request = (ActuatorRequest(context, None, None, wheel_servo=WheelServoTarget(
        .2, .2, NOW, NOW + 50_000_000, validity)) if servo else ActuatorRequest(context, .2, .2))
    command = gate.finalize(context, request, (snapshot.health,) if critical_health else (),
        LifecycleState.ACTIVE, None, snapshot.samples)
    assert command.safety_decision in {SafetyDecision.STOP, SafetyDecision.FAULT}
    assert command.reason == ("CRITICAL_DEVICE_FAILED" if critical_health else "LIDAR_SAFETY_MISSING")
    assert command.left_output == command.right_output == 0 and not command.enabled
    assert command.wheel_servo is None and writer.writes == (command,)


@pytest.mark.parametrize("backend", ["native", "slam_toolbox"])
@pytest.mark.parametrize("capture_map_hz", [0, 5])
def test_process_owner_never_imports_pyserial_or_exports_unbounded_sdk_scan(monkeypatch, backend, capture_map_hz):
    import v3.adapters.process_lidar_port as owner
    port, _, scan = _native_owner(backend=backend)
    raw = port.get_raw_scan_snapshot()
    stop, ready = threading.Event(), threading.Event()
    class Port:
        calls, stopped = 0, False
        def get_raw_scan_snapshot(self, *, after_revision=None):
            self.calls += 1
            if self.calls >= 2:
                stop.set()
            return raw if raw.raw_scan_id != after_revision else None
        def get_matcher_result(self): return None
        def get_relative_result(self): return None
        def get_runtime_status(self): return port.get_runtime_status()
        def stop(self): self.stopped = True
    process_port = Port()
    class History:
        def __init__(self, *_args): pass
        def lookup(self, _timestamp):
            raise AssertionError("unbounded SDK time must not request a deskew bracket")
    class Sender:
        sent_packets, dropped_packets = 0, 0
        def __init__(self, *_args, **_kwargs): pass
        def publish_scan(self, *_args, **_kwargs):
            raise AssertionError("unbounded SDK acquisition must never be exported to SLAM")
        def receive(self): return ()
        def close(self): pass
    real_import = builtins.__import__
    def guarded_import(name, *args, **kwargs):
        if name == "serial":
            raise AssertionError("SDK owner must not import/open the Python serial provider")
        return real_import(name, *args, **kwargs)
    monkeypatch.setattr(builtins, "__import__", guarded_import)
    monkeypatch.setattr(owner, "_SharedPoseHistory", History)
    monkeypatch.setattr(owner, "SlamToolboxSender", Sender)
    def open_port(config, _poses, serial_factory, **_kwargs):
        assert config.driver.provider == "slamtec_sdk" and serial_factory is None
        return process_port
    monkeypatch.setattr(owner, "open_native_lidar_port", open_port)
    monkeypatch.setattr(owner.time, "monotonic_ns", lambda: NOW)
    output, evidence = queue.Queue(8), queue.Queue(8)
    owner._lidar_owner_process_main(port.config, None, None, None, None,
        output, evidence, ready, stop, None, None, False, .08, 6., 2,
        resolved_config().edges.lidar_process, capture_map_hz=capture_map_hz, slam_session_id=11)
    state = output.get_nowait()
    assert state[0] == "state" and ready.is_set() and process_port.stopped
    compact = state[1]
    assert compact[0] == scan.revision and compact[5] == "ERROR"
    assert compact[7]["measurement_timing_valid"] is False
    assert "driver_metadata" not in compact[7]
    assert state[2] is None and state[4] is None
    assert state[3]["sdk_ref"] == SDK_REF and state[3]["sdk_adaptation"] == SDK_ADAPTATION
    if backend == "slam_toolbox":
        assert compact[6] == () and compact[7]["rotation_deskew"] == "SCAN_TIME_UNBOUNDED"
    if capture_map_hz:
        assert evidence.get_nowait()[0] == "raw_end"  # Never manufacture a timed map observation.
    else:
        raw_message = evidence.get_nowait()
        assert raw_message[0] == "raw"
        preserved = _unwire_raw(raw_message[1])
        assert preserved.raw_scan == scan.points
        assert preserved.summary["driver_metadata"]["supported_modes"][0] == MODES[0]
        assert evidence.get_nowait()[0] == "raw_end"
    assert evidence.empty() and output.empty()
