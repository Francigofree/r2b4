"""Pinned native SDK, real in-memory IChannel. No physical device is opened."""
from dataclasses import FrozenInstanceError
import os
from pathlib import Path
import shutil
import struct
import subprocess
import time

import pytest

from v3.adapters.rplidar_c1 import RplidarC1Config, decode_standard_packet
from v3.adapters.slamtec_lidar import (
    SDK_REF, MAX_NODES, SdkCapacityError, SdkLidarError,
    SlamtecLidarLibrary, SlamtecRplidarC1,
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


@pytest.mark.parametrize("changes", [dict(provider="other"), dict(provider="slamtec_sdk"),
    dict(scan_mode="Express"), dict(sdk_library_path=""), dict(sdk_library_path="library.so")])
def test_closed_sdk_configuration(changes):
    with pytest.raises(ValueError):
        RplidarC1Config(**changes)
