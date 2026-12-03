"""Pinned native SDK, real in-memory IChannel. No physical device is opened."""
from dataclasses import FrozenInstanceError, replace
import os
from pathlib import Path
import shutil
import struct
import subprocess
import time
from types import SimpleNamespace

import pytest

from v3.adapters.rplidar_c1 import RplidarC1Config, decode_standard_packet
from v3.adapters.slamtec_lidar import (
    SDK_REF, SDK_ADAPTATION, MAX_NODES, SdkCapacityError, SdkLidarError,
    SlamtecLidarLibrary, SlamtecRplidarC1, SdkNode, SdkScan, sdk_scan_to_rplidar,
)


@pytest.fixture(scope="module")
def sdk_library(tmp_path_factory):
    source = os.environ.get("R2B4_SLAMTEC_SDK_DIR")
    if source is None:
        pytest.skip("set R2B4_SLAMTEC_SDK_DIR to reviewed upstream source for native SDK pack")
    if shutil.which("cmake") is None or shutil.which("c++") is None:
        pytest.skip("native SDK pack requires CMake and C++ compiler")
    root = Path(__file__).resolve().parents[3]
    output = tmp_path_factory.mktemp("slamtec_sdk")
    subprocess.run(["cmake", "-S", str(root / "native/rplidar_sdk"), "-B", str(output),
        "-DSLAMTEC_SDK_DIR=" + str(Path(source).resolve()), "-DCMAKE_BUILD_TYPE=Release"],
        check=True, capture_output=True, text=True)
    subprocess.run(["cmake", "--build", str(output), "-j2"],
        check=True, capture_output=True, text=True)
    library = SlamtecLidarLibrary(output / "libr2b4_slamtec.so")
    def forbidden_open(*_args):
        raise AssertionError("physical native open is forbidden in the offline SDK pack")
    library._lib.r2_lidar_open = forbidden_open
    return library


def packet(angle: float, distance: float = 1.0, quality: int = 21, *, start=False):
    angle_q6 = round(angle * 64)
    return struct.pack("<BHH", (quality << 2) | (1 if start else 2),
                       (angle_q6 << 1) | 1, round(distance * 4000))


def scan_bytes(points):
    return b"".join(packet(angle, distance, quality, start=i == 0)
                    for i, (angle, distance, quality) in enumerate(points)) + packet(0, start=True)


def test_real_sdk_channel_standard_semantics_original_order_invalid_returns_and_time(sdk_library):
    values = [(359.5, .05, 0), (3.25, 0, 10), (197.125, 4.25, 63), (72, 12, 22)]
    wire = scan_bytes(values)
    with sdk_library.fixture() as fixture:
        assert fixture.info.model == 0x41
        assert [(m.name, m.id) for m in fixture.info.supported_modes] == [("Standard", 0)]
        assert fixture.poll() is None
        fixture.feed(wire)
        scan = fixture.poll(timeout_ms=200)
        assert scan is not None
        assert len(scan.nodes) == len(values)
        for i, node in enumerate(scan.nodes):
            reference = decode_standard_packet(wire[i*5:(i+1)*5]).point
            assert node.distance_q2_mm / 4000 == reference.distance_m
            assert abs(node.angle_q14 * 90 / 16384 - reference.angle_deg) <= 1 / 64
            assert node.quality >> 2 == reference.quality
            assert bool(node.flags & 1) == (i == 0)
        assert scan.nodes[0].angle_q14 > scan.nodes[1].angle_q14  # Never angle-sort.
        assert scan.first_sample_sdk_us * 1000 <= scan.received_monotonic_ns <= time.monotonic_ns()
        assert scan.time_source == "SDK_HOST_ESTIMATE"
        assert scan.timestamp_uncertainty_ns is None and scan.sdk_ref == SDK_REF
        assert scan.sdk_adaptation == SDK_ADAPTATION
        assert scan.scan_mode == "Standard" and scan.sample_duration_us == 200
        assert scan.model == 0x41 and scan.health_status == 0
        assert len(scan.serial_number) == 16
        with pytest.raises(FrozenInstanceError):
            scan.nodes = ()
        assert fixture.poll() is None  # Receipt/poll is not a new physical scan.


@pytest.mark.parametrize("chunk", [1, 2, 3, 5, 7, 19])
def test_partial_input_and_noise_use_upstream_framing(sdk_library, chunk):
    # SDK's loop descriptor delivers five-byte blocks to its upstream unpacker;
    # trailing noise completes the final block after resynchronization.
    wire = b"\0\0\0" + scan_bytes([(0, 1, 20), (90, 2, 21), (180, 3, 22)]) + b"\0\0"
    with sdk_library.fixture() as fixture:
        for offset in range(0, len(wire), chunk):
            fixture.feed(wire[offset:offset + chunk])
        scan = fixture.poll(timeout_ms=200)
        assert scan is not None and [n.distance_q2_mm for n in scan.nodes] == [4000, 8000, 12000]


def test_sdk_incomplete_revolution_never_publishes_and_scan_copy_does_not_alias(sdk_library):
    with sdk_library.fixture() as fixture:
        fixture.feed(packet(5) + packet(0, start=True) + packet(90, 2))
        assert fixture.poll(timeout_ms=10) is None
        fixture.feed(packet(0, start=True))
        first = fixture.poll(timeout_ms=200)
        assert len(first.nodes) == 2
        fixture.feed(packet(180, 9) + packet(0, start=True))
        second = fixture.poll(timeout_ms=200)
        assert second.nodes[1].distance_q2_mm == 36000
        assert first.nodes[1].distance_q2_mm == 8000


@pytest.mark.parametrize("count", [MAX_NODES, MAX_NODES + 13])
def test_sdk_internal_ceiling_never_claims_complete_coverage(sdk_library, count):
    wire = scan_bytes([(float(i % 360), 1, 20) for i in range(count)])
    with sdk_library.fixture() as fixture:
        fixture.feed(wire)
        with pytest.raises(SdkCapacityError, match="8192-node"):
            fixture.poll(timeout_ms=500)


def test_caller_capacity_never_returns_truncated_scan(sdk_library):
    with sdk_library.fixture() as fixture:
        fixture.feed(scan_bytes([(0, 1, 20), (90, 2, 20), (180, 3, 20)]))
        with pytest.raises(SdkCapacityError):
            fixture.poll(timeout_ms=200, capacity=2)


@pytest.mark.parametrize("angle", [360, 360 + 1/64, 511 + 63/64])
@pytest.mark.parametrize("malformed_start", [False, True])
def test_impossible_wire_angle_discards_whole_scan_and_resynchronizes(sdk_library, angle, malformed_start):
    with sdk_library.fixture() as fixture:
        # A partial scan already contains a plausible obstacle/free return.
        # Neither it nor a wrapped HQ point may become a fresh complete scan.
        damaged = (packet(0, 2, start=True) + packet(45, 3) +
                   packet(angle, 4, start=malformed_start) + packet(90, 5))
        fixture.feed(damaged)
        assert fixture.poll(timeout_ms=10) is None
        fixture.feed(packet(0, 6, start=True))
        assert fixture.poll(timeout_ms=10) is None
        fixture.feed(packet(120, 7) + packet(0, 8, start=True))
        recovered = fixture.poll(timeout_ms=200)
        assert [node.distance_q2_mm for node in recovered.nodes] == [24000, 28000]
        assert recovered.nodes[0].flags & 1
        assert recovered.sdk_adaptation == "standard-angle-guard-v1"


def test_largest_valid_wire_angle_is_preserved(sdk_library):
    with sdk_library.fixture() as fixture:
        fixture.feed(scan_bytes([(0, 1, 21), (359 + 63/64, 2, 22)]))
        scan = fixture.poll(timeout_ms=200)
        assert len(scan.nodes) == 2
        assert abs(scan.nodes[1].angle_q14 * 90 / 16384 - (359 + 63/64)) <= 1/64


@pytest.mark.parametrize("abi,adaptation", [(1, SDK_ADAPTATION), (2, "unreviewed")])
def test_loader_rejects_old_or_unreviewed_native_angle_behavior(tmp_path, monkeypatch, abi, adaptation):
    class Function:
        def __init__(self, value):
            self.value = value
        def __call__(self):
            return self.value
    native = SimpleNamespace(r2_lidar_abi_version=Function(abi),
        r2_lidar_sdk_ref=Function(SDK_REF.encode()),
        r2_lidar_adaptation_ref=Function(adaptation.encode()))
    monkeypatch.setattr("v3.adapters.slamtec_lidar.ctypes.CDLL", lambda _path: native)
    native_path = tmp_path / "unsupported.so"
    native_path.write_bytes(b"mock library; never dlopen")
    with pytest.raises(SdkLidarError, match="unsupported SLAMTEC"):
        SlamtecLidarLibrary(native_path)


def test_driver_preserves_unknown_timing_and_all_returns_through_native_port_interface(sdk_library):
    # Replace only the physical opener with the SDK in-memory channel. The SDK
    # driver, conversion thread, snapshot, stop and metadata remain production.
    connection = sdk_library.fixture()
    class FixtureLibrary:
        def open(self, port, baudrate, *, timeout_ms):
            assert port == "/dev/serial/by-id/c1-fixture" and baudrate == 460800
            return connection
    config = RplidarC1Config(port="/dev/serial/by-id/c1-fixture", stop_join_timeout_s=2,
        provider="slamtec_sdk", sdk_library_path=str(sdk_library.path))
    driver = SlamtecRplidarC1(config, library=FixtureLibrary(), source_sequence_base=40)
    try:
        assert driver.start() is True
        connection.feed(scan_bytes([(0, 0, 0), (90, 13, 60)]))
        deadline = time.monotonic() + 1
        while driver.get_latest_scan() is None and time.monotonic() < deadline:
            time.sleep(.002)
        scan = driver.get_latest_scan()
        assert scan is not None and scan.revision == 41 and scan.generation == 1
        assert [p.distance_m for p in scan.points] == [0, 13]
        assert all(p.received_monotonic_ns is None for p in scan.points)
        assert scan.sdk_first_sample_us is not None and scan.timestamp_uncertainty_ns is None
        assert scan.time_source == "SDK_HOST_ESTIMATE"
        status = driver.get_runtime_status()
        assert status["sdk_ref"] == SDK_REF and status["scan_mode"] == "Standard"
        assert status["point_timing_basis"] == "UNAVAILABLE"
        assert status["native_timestamp_support"] is False
        assert status["supported_modes"][0]["name"] == "Standard"
        assert status["loss_accounting"] == "SDK_INTERNAL_LOSS_UNOBSERVABLE"
    finally:
        driver.stop()
    assert driver.get_latest_scan() is None
    with pytest.raises(SdkLidarError, match="closed"):
        connection.poll()


def test_sdk_device_identity_validation_occurs_before_native_open(sdk_library):
    for path in ("/dev/ttyUSB0", "/dev/serial/by-id/", "random", "/dev/serial/by-id/a\0b"):
        with pytest.raises(ValueError, match="identity"):
            sdk_library.open(path, 460800, timeout_ms=100)
    with pytest.raises(ValueError, match="baudrate"):
        sdk_library.open("/dev/serial/by-id/fixture", 115200, timeout_ms=100)


def test_library_relative_path_is_independent_of_runtime_working_directory(sdk_library, monkeypatch, tmp_path):
    root = Path(__file__).resolve().parents[3]
    relative = os.path.relpath(sdk_library.path, root)
    monkeypatch.chdir(tmp_path)
    loaded = SlamtecLidarLibrary(relative)
    assert loaded.path == sdk_library.path


def test_backward_sdk_scan_clock_is_rejected_without_replacing_last_snapshot(sdk_library):
    with sdk_library.fixture() as fixture:
        fixture.feed(scan_bytes([(0, 1, 20), (90, 2, 20)]))
        scan = fixture.poll(timeout_ms=200)
    config = RplidarC1Config(provider="slamtec_sdk", sdk_library_path=str(sdk_library.path))
    driver = SlamtecRplidarC1(config, library=sdk_library)
    driver._accept(scan)
    previous = driver.get_latest_scan()
    with pytest.raises(SdkLidarError, match="backwards"):
        driver._accept(replace(scan, first_sample_sdk_us=scan.first_sample_sdk_us - 1))
    assert driver.get_latest_scan() is previous


@pytest.mark.parametrize("changes", [dict(provider="other"), dict(provider="slamtec_sdk"),
    dict(scan_mode="Express"), dict(sdk_library_path=""), dict(sdk_library_path="library.so")])
def test_closed_sdk_configuration(changes):
    with pytest.raises(ValueError):
        RplidarC1Config(**changes)


def _estimated_sdk_scan():
    return SdkScan((SdkNode(49152, 4000, 84, 1), SdkNode(0, 0, 0, 0),
                    SdkNode(16384, 8000, 252, 0)),
        2_000_000, 2_100_000_000, 200., 0, "Standard", 0x41, 258, 18, 0, bytes(16))


def test_sdk_estimate_policy_preserves_order_and_uses_nominal_sample_times():
    native = _estimated_sdk_scan()
    unqualified = sdk_scan_to_rplidar(native, revision=1, generation=2)
    assert unqualified.timestamp_uncertainty_ns is None
    assert all(p.measurement_monotonic_ns is None for p in unqualified.points)
    scan = sdk_scan_to_rplidar(native, revision=1, generation=2,
        timestamp_uncertainty_ns=20_000_000)
    assert scan.timestamp_uncertainty_ns == 20_000_000
    assert scan.time_source == "SDK_HOST_ESTIMATE"
    assert [(p.angle_deg, p.distance_m, p.quality) for p in scan.points] == [
        (270., 1., 21), (0., 0., 0), (90., 2., 63)]
    assert [p.measurement_monotonic_ns for p in scan.points] == [
        2_000_000_000, 2_000_200_000, 2_000_400_000]
    assert scan.scan_start_monotonic_ns == 2_000_000_000
    assert scan.scan_end_monotonic_ns == scan.captured_monotonic_ns == native.received_monotonic_ns
    assert scan.measurement_monotonic_ns == 2_050_000_000
    assert all(p.received_monotonic_ns is None for p in scan.points)


def test_sdk_ray_beyond_receipt_tolerance_is_rejected_without_advancing_driver_snapshot():
    config = RplidarC1Config(provider="slamtec_sdk", sdk_library_path="not-opened.so",
        sdk_timestamp_uncertainty_ns=20_000_000)
    driver = SlamtecRplidarC1(config, library=SimpleNamespace())
    native = _estimated_sdk_scan()
    driver._accept(native)
    previous = driver.get_latest_scan()
    invalid = replace(native, first_sample_sdk_us=2_121_000)
    with pytest.raises(SdkLidarError, match="exceeds scan receipt tolerance"):
        driver._accept(invalid)
    assert driver.get_latest_scan() is previous
    driver._accept(replace(native, first_sample_sdk_us=2_001_000))
    assert driver.get_latest_scan().revision == previous.revision + 1
    status = driver.get_runtime_status()
    assert status["timing_policy"] == "SDK_ESTIMATE_WITH_ALLOWANCE"
    assert status["physical_time_qualified"] is False
    assert status["native_timestamp_support"] is False
    assert status["timestamp_uncertainty_ns"] == 20_000_000


def test_sdk_jitter_correction_moves_entire_nominal_scan_earlier_within_tolerance():
    native = replace(_estimated_sdk_scan(), first_sample_sdk_us=2_102_600)
    scan = sdk_scan_to_rplidar(native, revision=1, generation=2,
        timestamp_uncertainty_ns=20_000_000)
    assert scan.sdk_first_sample_us == native.first_sample_sdk_us
    assert scan.scan_start_monotonic_ns == 2_099_600_000
    assert scan.scan_end_monotonic_ns == native.received_monotonic_ns
    assert [p.measurement_monotonic_ns for p in scan.points] == [
        2_099_600_000, 2_099_800_000, 2_100_000_000]
    assert all(p.measurement_monotonic_ns <= native.first_sample_sdk_us * 1000 + i * 200_000
               for i, p in enumerate(scan.points))
    assert scan.timestamp_uncertainty_ns == 20_000_000


@pytest.mark.parametrize("value", [True, -1, 0, .02, "20000000"])
def test_sdk_timing_tolerance_is_a_positive_integer(value):
    with pytest.raises(ValueError, match="sdk_timestamp_uncertainty_ns"):
        RplidarC1Config(provider="slamtec_sdk", sdk_library_path="not-opened.so",
            sdk_timestamp_uncertainty_ns=value)


def test_python_provider_rejects_sdk_specific_timing_tolerance():
    with pytest.raises(ValueError, match="sdk_timestamp_uncertainty_ns"):
        RplidarC1Config(sdk_timestamp_uncertainty_ns=20_000_000)


def test_sensor_only_probe_real_sdk_raw_mcap_and_imu_without_actuators(sdk_library, tmp_path, monkeypatch):
    import builtins
    import threading
    from rig import resolved_config
    from tools._lidar_sensor_measurement import measure_lidar
    from tools.mcap.verify import verify
    from v3.mcap_reader import McapReader, RAW_LIDAR_TOPIC, EVENT_TOPIC, TICK_TOPIC

    fixture = sdk_library.fixture()
    stopped = threading.Event()
    values = [(359.5, .05, 0), (3.25, 0, 10), (197.125, 4.25, 63), (72, 12, 22)]
    wire = b"".join(packet(a, d, q, start=i == 0) for i, (a, d, q) in enumerate(values))
    def feed():
        while not stopped.wait(.04):
            fixture.feed(wire)
    thread = threading.Thread(target=feed)
    class Connection:
        info = fixture.info
        def poll(self, **kwargs): return fixture.poll(**kwargs)
        def close(self):
            stopped.set()
            thread.join(1)
            assert not thread.is_alive()
            fixture.close()
    class Library:
        opens = 0
        def open(self, port, baudrate, **kwargs):
            self.opens += 1
            thread.start()
            return Connection()
    class Bus:
        closed = False
        def read_byte_data(self, address, register):
            return {0:0xa0, 0x35:0xff, 0x39:5, 0x3a:0}[register]
        def write_byte_data(self, *args): pass
        def read_i2c_block_data(self, *args):
            data = [0]*32
            data[6:8] = [0xa0, 0x05]  # 90 degrees, native sensor heading.
            return data
        def close(self): self.closed = True
    real_import = builtins.__import__
    def guarded_import(name, *args, **kwargs):
        assert name.split(".")[0] not in {"lgpio", "serial"}, "probe opened a legacy hardware path"
        return real_import(name, *args, **kwargs)
    library, bus = Library(), Bus()
    resolved = resolved_config()
    resolved = replace(resolved, lidar=replace(resolved.lidar,
        driver=replace(resolved.lidar.driver, sdk_timestamp_uncertainty_ns=None)))
    monkeypatch.setattr(builtins, "__import__", guarded_import)
    report = measure_lidar(resolved, port="/dev/serial/by-id/offline-fixture",
        library_path=str(sdk_library.path), duration_s=1., output_dir=tmp_path/"probe",
        with_imu=True, library=library, open_bus=lambda _:bus, progress=lambda _:None)
    assert report["status"] == "PASS", report
    assert library.opens == 1 and bus.closed and stopped.is_set()
    assert report["scan_count"] >= 2 and report["imu_sample_count"] > 0
    assert report["motors_opened"] is report["encoders_opened"] is report["motion_qualified"] is False
    reader = McapReader(report["capture_path"])
    scans = [row for _, row in reader.iter_json_messages(topics=[RAW_LIDAR_TOPIC])]
    assert len(scans) == report["scan_count"]
    for point, expected in zip(scans[0]["points"], values, strict=True):
        assert point[0] == pytest.approx(expected[0], abs=1/64)
        assert point[1:] == list(expected[1:])
    assert scans[0]["point_measurement_monotonic_ns"] == [None]*4
    assert scans[0]["summary"]["timestamp_uncertainty_ns"] is None
    assert scans[0]["summary"]["measurement_timing_valid"] is False
    assert not list(reader.iter_json_messages(topics=[TICK_TOPIC]))
    events = [row for _, row in reader.iter_json_messages(topics=[EVENT_TOPIC])]
    imu = [r["payload"] for r in events if r.get("source_topic") == "v3.sensor_imu"]
    assert len(imu) == report["imu_sample_count"] and imu[0]["heading_deg"] == 90.
    for sample in imu:
        assert sample["captured_monotonic_ns"] <= sample["read_started_monotonic_ns"]
        assert sample["read_started_monotonic_ns"] <= sample["read_completed_monotonic_ns"] <= sample["observed_monotonic_ns"]
        assert sample["sample_time_qualified"] is False
        assert sample["sample_time_latest_ns"] is None
    final = events[-1]
    assert final["integrity"]["complete"] is True
    assert final["integrity"]["replay_complete"] is False
    assert verify(report["capture_path"])["status"] == "PASS"


@pytest.mark.parametrize("problem", ("poll_error", "poll_stall", "clock_backwards", "operator_stop", "imu_error", "close_error"))
def test_sensor_probe_failure_closes_once_keeps_mcap_and_never_reconnects(sdk_library, tmp_path, monkeypatch, problem):
    from rig import resolved_config
    from tools._lidar_sensor_measurement import measure_lidar
    from tools.mcap.verify import verify
    from v3.mcap_reader import McapReader, RAW_LIDAR_TOPIC
    fixture = sdk_library.fixture()
    fixture.feed(scan_bytes([(0, 1, 20), (90, 2, 20)]))
    first = fixture.poll(timeout_ms=200)
    import time
    original_clock = time.monotonic_ns
    clock_offset = 0
    monkeypatch.setattr(time, "monotonic_ns", lambda: original_clock() + clock_offset)
    class Connection:
        info = fixture.info
        polls = closes = 0
        def poll(self, **kwargs):
            nonlocal clock_offset
            self.polls += 1
            if self.polls == 1: return first
            if problem == "poll_stall":
                clock_offset += 1_000_000_000
                return None
            if problem == "clock_backwards":
                return replace(first, first_sample_sdk_us=first.first_sample_sdk_us-1)
            raise OSError("fixture transport failed")
        def close(self):
            self.closes += 1
            fixture.close()
            if problem == "close_error": raise OSError("fixture close failed")
    connection = Connection()
    class Library:
        opens = 0
        def open(self, *args, **kwargs):
            self.opens += 1
            return connection
    def bad_bus(_): raise OSError("fixture IMU missing")
    library = Library()
    report = measure_lidar(resolved_config(), port="/dev/serial/by-id/offline-fixture",
        library_path=str(sdk_library.path), duration_s=1., output_dir=tmp_path/"failed-probe",
        with_imu=problem=="imu_error", library=library, open_bus=bad_bus,
        stop_requested=lambda:problem=="operator_stop" and connection.polls > 0,
        progress=lambda _:None)
    assert report["status"] == "FAIL"
    assert library.opens == connection.closes == 1
    assert connection.polls <= 2
    if problem == "poll_stall":
        assert report["poll_count"] == 2
        assert report["last_poll_returned_scan"] is False
        assert report["max_poll_duration_ns"] >= 1_000_000_000
        assert report["last_scan_observation_gap_ns"] > report["stream_stale_limit_ns"]
        assert any("stream/poll stalled" in error for error in report["errors"])
    if problem != "imu_error":
        assert report["scan_count"] == 1
        assert len(list(McapReader(report["capture_path"]).iter_json_messages(topics=[RAW_LIDAR_TOPIC]))) == 1
    assert Path(report["capture_path"]).is_file()
    assert verify(report["capture_path"])["status"] == "PASS"
