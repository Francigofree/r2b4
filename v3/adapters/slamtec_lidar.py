"""Pinned SLAMTEC SDK edge. Loading and fixture calls never open a device.

The SDK's Linux first-node timestamp is CLOCK_MONOTONIC in microseconds,
estimated from host decode time. USB buffering/scheduling delay has no measured
upper bound here. The SDK production configuration supplies a normal operating
allowance for nominal per-ray estimates; this is not physical timestamp
qualification. An explicit None retains unknown timing for historical evidence.
"""
from __future__ import annotations

import ctypes
from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time

from .rplidar_c1 import RplidarC1Config, RplidarPoint, RplidarScan

SDK_REF = "99478e5fb90de3b4a6db0080acacd373f8b36869"
SDK_ADAPTATION = "standard-angle-guard-v1"
MAX_NODES = 8192


class SdkLidarError(RuntimeError):
    pass


class SdkCapacityError(SdkLidarError):
    pass


class _Node(ctypes.Structure):
    _fields_ = [("distance_q2_mm", ctypes.c_uint32), ("angle_q14", ctypes.c_uint16),
                ("quality", ctypes.c_uint8), ("flags", ctypes.c_uint8)]


class _Scan(ctypes.Structure):
    _fields_ = [("first_sample_sdk_us", ctypes.c_uint64),
                ("received_monotonic_ns", ctypes.c_uint64),
                ("count", ctypes.c_uint32), ("sdk_result", ctypes.c_uint32),
                ("sample_duration_us", ctypes.c_float),
                ("scan_mode_id", ctypes.c_uint16), ("firmware_version", ctypes.c_uint16),
                ("model", ctypes.c_uint8), ("hardware_version", ctypes.c_uint8),
                ("health_status", ctypes.c_uint8),
                ("serial_number", ctypes.c_uint8 * 16), ("scan_mode", ctypes.c_char * 64)]


class _Mode(ctypes.Structure):
    _fields_ = [("sample_duration_us", ctypes.c_float), ("maximum_distance_m", ctypes.c_float),
                ("id", ctypes.c_uint16), ("answer_type", ctypes.c_uint8),
                ("name", ctypes.c_char * 64)]


@dataclass(frozen=True, slots=True)
class SdkNode:
    angle_q14: int
    distance_q2_mm: int
    quality: int
    flags: int


@dataclass(frozen=True, slots=True)
class SdkScan:
    nodes: tuple[SdkNode, ...]
    first_sample_sdk_us: int
    received_monotonic_ns: int
    sample_duration_us: float
    scan_mode_id: int
    scan_mode: str
    model: int
    firmware_version: int
    hardware_version: int
    health_status: int
    serial_number: bytes
    time_source: str = "SDK_HOST_ESTIMATE"
    timestamp_uncertainty_ns: int | None = None
    sdk_ref: str = SDK_REF
    sdk_adaptation: str = SDK_ADAPTATION


@dataclass(frozen=True, slots=True)
class SdkMode:
    id: int
    name: str
    sample_duration_us: float
    maximum_distance_m: float
    answer_type: int


@dataclass(frozen=True, slots=True)
class SdkInfo:
    model: int
    firmware_version: int
    hardware_version: int
    health_status: int
    serial_number: bytes
    selected_mode_id: int
    supported_modes: tuple[SdkMode, ...]


def sdk_scan_to_rplidar(scan: SdkScan, *, revision: int, generation: int,
                       timestamp_uncertainty_ns: int | None = None) -> RplidarScan:
    """Preserve acquisition order and the configured SDK timing tolerance.

    The allowance is an operating assumption, not a measured USB delay bound.
    Nominal sample times never come from angle order or a fresh receipt time.
    """
    start = scan.first_sample_sdk_us * 1000
    end = scan.received_monotonic_ns
    estimated_times = None
    if timestamp_uncertainty_ns is not None:
        if type(timestamp_uncertainty_ns) is not int or timestamp_uncertainty_ns <= 0:
            raise ValueError("timestamp_uncertainty_ns must be a positive integer or None")
        if (not scan.nodes or not math.isfinite(scan.sample_duration_us)
                or scan.sample_duration_us <= 0):
            raise SdkLidarError("invalid nominal SDK sample timing")
        end = start + round((len(scan.nodes) - 1) * scan.sample_duration_us * 1000)
        # Host batching shifts the SDK first-node estimate. Correct a nominal
        # future tail by moving the entire estimate earlier, preserving nominal
        # spacing and order. The original SDK timestamp remains provenance.
        shift = max(0, end - scan.received_monotonic_ns)
        if shift > timestamp_uncertainty_ns or start < shift:
            raise SdkLidarError("nominal SDK ray time exceeds scan receipt tolerance")
        start -= shift
        end -= shift
        estimated_times = tuple(start + round(i * scan.sample_duration_us * 1000)
                                for i in range(len(scan.nodes)))
    points = tuple(RplidarPoint(node.angle_q14 * 90.0 / 16384.0,
                               node.distance_q2_mm / 4000.0, node.quality >> 2,
                               measurement_monotonic_ns=None if estimated_times is None else estimated_times[i])
                   for i, node in enumerate(scan.nodes))
    return RplidarScan(revision, end, start, end, start + (end - start) // 2,
        points, time_source=scan.time_source, timestamp_uncertainty_ns=timestamp_uncertainty_ns,
        sdk_first_sample_us=scan.first_sample_sdk_us,
        sample_duration_us=scan.sample_duration_us, sdk_ref=scan.sdk_ref,
        generation=generation)


class SdkConnection:
    """Single SDK owner. Internal buffers are never returned to Python callers."""

    def __init__(self, library: "SlamtecLidarLibrary", handle: ctypes.c_void_p, *, fixture=False):
        self._library, self._handle, self._fixture = library, handle, fixture
        self._nodes = (_Node * MAX_NODES)()
        self._lock = threading.Lock()
        self.info = self._info()

    def _info(self) -> SdkInfo:
        info, modes = _Scan(), (_Mode * 64)()
        result = self._library._lib.r2_lidar_info(self._handle, ctypes.byref(info), modes, 64)
        if not 1 <= result <= 64:
            self.close()
            raise SdkLidarError("SDK supported mode metadata invalid")
        values = tuple(SdkMode(m.id, bytes(m.name).decode("ascii", errors="strict"),
                              float(m.sample_duration_us), float(m.maximum_distance_m), m.answer_type)
                       for m in modes[:result])
        if any(not math.isfinite(m.sample_duration_us) or m.sample_duration_us <= 0
               or not math.isfinite(m.maximum_distance_m) or m.maximum_distance_m <= 0 for m in values):
            self.close()
            raise SdkLidarError("SDK supported mode physical metadata invalid")
        return SdkInfo(info.model, info.firmware_version, info.hardware_version,
                       info.health_status, bytes(info.serial_number), info.scan_mode_id, values)

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()

    def close(self) -> None:
        with self._lock:
            if self._handle:
                handle, self._handle = self._handle, ctypes.c_void_p()
                if self._library._lib.r2_lidar_close(handle) != 0:
                    raise SdkLidarError("SLAMTEC SDK close failed")

    def feed(self, data: bytes) -> None:
        if not self._fixture or not isinstance(data, bytes) or not data or len(data) > 1_048_576:
            raise ValueError("fixture feed requires 1..1048576 bytes")
        with self._lock:
            if not self._handle:
                raise SdkLidarError("SDK connection closed")
            if self._library._lib.r2_lidar_fixture_feed(self._handle, data, len(data)) != 0:
                raise SdkCapacityError("fixture input capacity exceeded")

    def poll(self, *, timeout_ms: int = 0, capacity: int = MAX_NODES) -> SdkScan | None:
        if type(timeout_ms) is not int or not 0 <= timeout_ms <= 2000:
            raise ValueError("timeout_ms must be within 0..2000")
        if type(capacity) is not int or not 1 <= capacity <= MAX_NODES:
            raise ValueError("capacity must be within 1..8192")
        scan = _Scan()
        with self._lock:
            if not self._handle:
                raise SdkLidarError("SDK connection closed")
            result = self._library._lib.r2_lidar_poll(
                self._handle, self._nodes, capacity, timeout_ms, ctypes.byref(scan))
            if result == 1:
                return None
            if result == -2:
                raise SdkCapacityError("incomplete SDK scan: output capacity or 8192-node ceiling")
            if result != 0:
                raise SdkLidarError(f"SLAMTEC SDK poll failed: {scan.sdk_result:#x}")
            if (not 0 < scan.count < MAX_NODES or scan.count > capacity
                    or not self._nodes[0].flags & 1
                    or not math.isfinite(scan.sample_duration_us) or scan.sample_duration_us <= 0
                    or scan.first_sample_sdk_us * 1000 > scan.received_monotonic_ns):
                raise SdkLidarError("invalid SDK scan metadata")
            nodes = tuple(SdkNode(n.angle_q14, n.distance_q2_mm, n.quality, n.flags)
                          for n in self._nodes[:scan.count])
            return SdkScan(nodes, scan.first_sample_sdk_us, scan.received_monotonic_ns,
                           float(scan.sample_duration_us), scan.scan_mode_id,
                           bytes(scan.scan_mode).decode("ascii", errors="strict"),
                           scan.model, scan.firmware_version, scan.hardware_version,
                           scan.health_status, bytes(scan.serial_number))


class SlamtecLidarLibrary:
    def __init__(self, path: str | Path):
        # Explicit path: no implicit dlopen search, compilation, network or device discovery.
        candidate = Path(path)
        if not candidate.is_absolute():
            candidate = Path(__file__).resolve().parents[2] / candidate
        self.path = candidate.resolve(strict=True)
        self._lib = ctypes.CDLL(str(self.path))
        lib, pointer, u32 = self._lib, ctypes.c_void_p, ctypes.c_uint32
        lib.r2_lidar_abi_version.argtypes, lib.r2_lidar_abi_version.restype = [], u32
        lib.r2_lidar_sdk_ref.argtypes, lib.r2_lidar_sdk_ref.restype = [], ctypes.c_char_p
        if lib.r2_lidar_abi_version() != 2 or lib.r2_lidar_sdk_ref().decode("ascii") != SDK_REF:
            raise SdkLidarError("unsupported SLAMTEC bridge ABI or SDK ref")
        lib.r2_lidar_adaptation_ref.argtypes, lib.r2_lidar_adaptation_ref.restype = [], ctypes.c_char_p
        if lib.r2_lidar_adaptation_ref().decode("ascii") != SDK_ADAPTATION:
            raise SdkLidarError("unsupported SLAMTEC SDK adaptation")
        lib.r2_lidar_open.argtypes = [ctypes.c_char_p, u32, u32, ctypes.POINTER(pointer)]
        lib.r2_lidar_fixture_open.argtypes = [ctypes.POINTER(pointer)]
        lib.r2_lidar_fixture_feed.argtypes = [pointer, pointer, ctypes.c_size_t]
        lib.r2_lidar_poll.argtypes = [pointer, ctypes.POINTER(_Node), u32, u32, ctypes.POINTER(_Scan)]
        lib.r2_lidar_info.argtypes = [pointer, ctypes.POINTER(_Scan), ctypes.POINTER(_Mode), u32]
        lib.r2_lidar_close.argtypes = [pointer]
        for name in ("open", "fixture_open", "fixture_feed", "poll", "info", "close"):
            getattr(lib, "r2_lidar_" + name).restype = ctypes.c_int

    def fixture(self) -> SdkConnection:
        handle = ctypes.c_void_p()
        if self._lib.r2_lidar_fixture_open(ctypes.byref(handle)) != 0 or not handle:
            raise SdkLidarError("SDK in-memory channel startup failed")
        return SdkConnection(self, handle, fixture=True)

    def open(self, port: str, baudrate: int, *, timeout_ms: int) -> SdkConnection:
        if (not isinstance(port, str) or not port.startswith("/dev/serial/by-id/")
                or "\0" in port or Path(port).parent != Path("/dev/serial/by-id")
                or Path(port).name in {"", ".", ".."}):
            raise ValueError("SDK requires an explicit stable /dev/serial/by-id identity")
        if type(baudrate) is not int or baudrate != 460800:
            raise ValueError("reviewed C1 baudrate is 460800")
        if type(timeout_ms) is not int or not 1 <= timeout_ms <= 2000:
            raise ValueError("timeout_ms must be within 1..2000")
        handle = ctypes.c_void_p()
        if self._lib.r2_lidar_open(port.encode(), baudrate, timeout_ms, ctypes.byref(handle)) != 0 or not handle:
            raise SdkLidarError("SDK C1 identity/health/Standard scan startup failed")
        return SdkConnection(self, handle)


class SlamtecRplidarC1:
    """NativeScanDriver implementation inside the existing LiDAR owner process."""

    def __init__(self, config: RplidarC1Config, *, library_path: str | Path | None = None,
                 source_sequence_base: int = 0, library: SlamtecLidarLibrary | None = None):
        if not isinstance(config, RplidarC1Config):
            raise TypeError("config must be RplidarC1Config")
        if type(source_sequence_base) is not int or source_sequence_base < 0:
            raise ValueError("source_sequence_base must be non-negative integer")
        path = library_path if library_path is not None else config.sdk_library_path
        if library is None and path is None:
            raise ValueError("SDK driver requires explicit library path")
        self.config = config
        self._library = library if library is not None else SlamtecLidarLibrary(path)
        self._connection: SdkConnection | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: RplidarScan | None = None
        self._revision, self._generation = source_sequence_base, 0
        self._last_error, self._sdk_status = "", {}
        self._running = False
        self._last_scan_ns = 0
        self._started_ns = 0
        self._last_sdk_first_us: int | None = None

    def start(self) -> bool:
        with self._lock:
            if self._running:
                return True
            self._stop.clear()
        try:
            self._connect()
        except Exception as exc:
            with self._lock:
                self._last_error = f"{type(exc).__name__}:{exc}"
            return False
        with self._lock:
            self._running = True
        self._thread = threading.Thread(target=self._run, name="v3-slamtec-c1", daemon=False)
        self._thread.start()
        return True

    def _connect(self) -> None:
        if self.config.port is None:
            raise ValueError("SDK C1 provider requires explicit stable by-id port")
        connection = self._library.open(self.config.port, self.config.baudrate,
            timeout_ms=min(2000, max(1, math.ceil(self.config.read_timeout_s * 1000))))
        with self._lock:
            self._connection = connection
            self._generation += 1
            self._latest = None
            self._last_scan_ns = 0
            self._last_sdk_first_us = None
            self._started_ns = time.monotonic_ns()
            self._last_error = ""
            info = connection.info
            self._sdk_status = {"model": info.model, "firmware_version": info.firmware_version,
                "hardware_version": info.hardware_version, "health_status": info.health_status,
                "serial_number": info.serial_number.hex(), "scan_mode_id": info.selected_mode_id,
                "supported_modes": tuple({"id": mode.id, "name": mode.name,
                    "sample_duration_us": mode.sample_duration_us,
                    "maximum_distance_m": mode.maximum_distance_m,
                    "answer_type": mode.answer_type} for mode in info.supported_modes)}

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(self.config.stop_join_timeout_s)
            if thread.is_alive():
                raise RuntimeError("SLAMTEC acquisition did not stop within process-owner deadline")
        self._thread = None
        self._disconnect()
        with self._lock:
            self._running = False

    def _disconnect(self) -> None:
        with self._lock:
            connection, self._connection = self._connection, None
            self._latest = None
        if connection is not None:
            connection.close()

    def get_latest_scan(self) -> RplidarScan | None:
        with self._lock:
            return self._latest

    def get_runtime_status(self) -> dict[str, object]:
        now = time.monotonic_ns()
        with self._lock:
            latest = self._latest
            return {**self._sdk_status, "running": self._running,
                "connected": self._connection is not None, "port": self.config.port,
                "baudrate": self.config.baudrate, "scan_revision": self._revision,
                "scan_age_s": float("inf") if latest is None else
                    max(0, now - latest.captured_monotonic_ns) / 1e9,
                "scan_measurement_age_s": float("inf") if latest is None else
                    max(0, now - latest.measurement_monotonic_ns) / 1e9,
                "last_data_age_s": float("inf") if not self._last_scan_ns else
                    max(0, now - self._last_scan_ns) / 1e9,
                "stream_seen": bool(self._last_scan_ns), "last_error": self._last_error,
                "generation": self._generation, "sdk_ref": SDK_REF,
                "sdk_abi_version": 2, "sdk_adaptation": SDK_ADAPTATION,
                "time_source": "SDK_HOST_ESTIMATE",
                "timestamp_uncertainty_ns": self.config.sdk_timestamp_uncertainty_ns,
                "timing_policy": ("SDK_ESTIMATE_UNQUALIFIED"
                    if self.config.sdk_timestamp_uncertainty_ns is None else "SDK_ESTIMATE_WITH_ALLOWANCE"),
                "physical_time_qualified": False,
                "nominal_timing_shift_ns": (0 if latest is None else
                    latest.sdk_first_sample_us * 1000 - latest.scan_start_monotonic_ns),
                "native_timestamp_support": False,
                "point_timing_basis": ("UNAVAILABLE" if self.config.sdk_timestamp_uncertainty_ns is None
                    else "SDK_FIRST_SAMPLE_AND_NOMINAL_PERIOD_ESTIMATE"),
                "loss_accounting": "SDK_INTERNAL_LOSS_UNOBSERVABLE"}

    def _accept(self, scan: SdkScan) -> None:
        # Preserve every return, including range=0 and quality=0, in acquisition
        # order. Geometry/validity filtering belongs to the existing consumers.
        end = scan.received_monotonic_ns
        with self._lock:
            if self._last_sdk_first_us is not None and scan.first_sample_sdk_us < self._last_sdk_first_us:
                raise SdkLidarError("SDK scan clock moved backwards; generation requires revalidation")
            projected = sdk_scan_to_rplidar(scan, revision=self._revision + 1,
                generation=self._generation,
                timestamp_uncertainty_ns=self.config.sdk_timestamp_uncertainty_ns)
            self._last_sdk_first_us = scan.first_sample_sdk_us
            self._revision += 1
            self._latest = projected
            self._last_scan_ns = end
            self._sdk_status = {**self._sdk_status, "model": scan.model, "firmware_version": scan.firmware_version,
                "hardware_version": scan.hardware_version, "health_status": scan.health_status,
                "serial_number": scan.serial_number.hex(), "scan_mode": scan.scan_mode,
                "scan_mode_id": scan.scan_mode_id, "sample_duration_us": scan.sample_duration_us}

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                try:
                    with self._lock:
                        connection = self._connection
                    if connection is None:
                        if self._stop.wait(self.config.reconnect_interval_s):
                            break
                        self._connect()
                        continue
                    scan = connection.poll(timeout_ms=0)
                    if scan is not None:
                        self._accept(scan)
                    with self._lock:
                        reference = self._last_scan_ns or self._started_ns
                        limit = self.config.stale_timeout_s if self._last_scan_ns else self.config.startup_grace_s
                    if time.monotonic_ns() - reference > limit * 1e9:
                        raise SdkLidarError("SDK complete scan stream stale")
                    self._stop.wait(0.005)
                except Exception as exc:
                    with self._lock:
                        self._last_error = f"{type(exc).__name__}:{exc}"
                    self._disconnect()
        finally:
            self._disconnect()
            with self._lock:
                self._running = False


__all__ = ["SDK_REF", "SDK_ADAPTATION", "MAX_NODES", "SdkLidarError", "SdkCapacityError", "SdkNode",
           "SdkScan", "SdkMode", "SdkInfo", "SdkConnection", "SlamtecLidarLibrary", "SlamtecRplidarC1",
           "sdk_scan_to_rplidar"]
