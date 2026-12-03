"""Sensor-only mode of v3_sensor_measurement; no control or actuator owner.

Reuses the production SDK projection, geometry reduction and MCAP consumer.
The caller holds the launcher's hardware guard for the entire session. A single
SDK connection is polled here; no driver thread, reconnect, matcher or fake pose.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import tempfile
import time

from v3.adapters.bno055_device import NativeBno055Device
from v3.adapters.native_lidar_port import NativeRawLidarSnapshot, _sector_summary
from v3.adapters.slamtec_lidar import (
    MAX_NODES, SDK_ADAPTATION, SDK_REF, SlamtecLidarLibrary, sdk_scan_to_rplidar,
)
from v3.mcap_capture import McapCaptureConfig, McapCaptureConsumer
from v3.observation import ObservationHub


PROJECT_ROOT = Path(__file__).resolve().parents[1]


def measure_lidar(resolved, *, port: str, library_path: str, duration_s: float,
                  with_imu: bool = False, output_dir: Path | None = None,
                  stop_requested=lambda: False, library=None, open_bus=None,
                  progress=print) -> dict:
    """Finite diagnostic; injected library/bus are also used by offline fixtures.

    PASS covers a progressing stream with valid returns and loss-free recording
    at this boundary. It never qualifies physical timing, SDK-internal loss,
    localization, deskew, fusion, or motion safety.
    """
    if not math.isfinite(duration_s) or not 1 <= duration_s <= 1800:
        raise ValueError("duration_s must be within 1..1800")
    if (not port.startswith("/dev/serial/by-id/")
            or Path(port).parent != Path("/dev/serial/by-id") or "\0" in port):
        raise ValueError("an explicit stable /dev/serial/by-id/... C1 port is required")
    config = replace(resolved.lidar, driver=replace(resolved.lidar.driver,
        provider="slamtec_sdk", port=port, sdk_library_path=library_path))
    if output_dir is None:
        (PROJECT_ROOT / "tmp").mkdir(exist_ok=True)
        destination = Path(tempfile.mkdtemp(prefix="lidar_sensor_", dir=PROJECT_ROOT / "tmp"))
    else:
        destination = Path(output_dir).resolve()
        destination.mkdir(parents=True, exist_ok=False)
    report = {
        "schema": "R2B4_LIDAR_SENSOR_MEASUREMENT_V1", "status": "FAIL",
        "output_dir": str(destination), "capture_path": str(destination / "capture.mcap"),
        "config_snapshot_id": resolved.snapshot_id,
        "scope": "SENSOR_ONLY_NO_CONTROL", "motors_opened": False,
        "encoders_opened": False, "motion_qualified": False, "replay_complete": False,
        "time_source": "SDK_HOST_ESTIMATE",
        "timestamp_uncertainty_ns": config.driver.sdk_timestamp_uncertainty_ns,
        "timing_policy": ("SDK_ESTIMATE_UNQUALIFIED"
            if config.driver.sdk_timestamp_uncertainty_ns is None else "SDK_ESTIMATE_WITH_ALLOWANCE"),
        "physical_time_qualified": False,
        "point_timing_basis": ("UNAVAILABLE" if config.driver.sdk_timestamp_uncertainty_ns is None
            else "SDK_FIRST_SAMPLE_AND_NOMINAL_PERIOD_ESTIMATE"),
        "max_nominal_timing_shift_ns": 0,
        "loss_accounting": "SDK_INTERNAL_LOSS_UNOBSERVABLE",
        "scan_count": 0, "valid_return_scan_count": 0, "imu_sample_count": 0,
        "operator_stopped": False, "errors": [], "max_receipt_gap_ns": 0,
        "poll_count": 0, "max_poll_duration_ns": 0,
        "last_poll_duration_ns": None, "last_poll_returned_scan": None,
        "last_scan_observation_gap_ns": None,
        "stream_stale_limit_ns": int(config.driver.stale_timeout_s * 1e9),
        "last_sectors": {}, "last_imu": None,
    }
    hub = ObservationHub()
    subscription = hub.subscribe_reliable("sensor-measurement", capacity=256, required=True)
    capture = McapCaptureConsumer(destination.name, destination / "capture.mcap",
        subscription=subscription,
        configuration={"resolved_robot": resolved, "measurement_lidar": config},
        metadata={"purpose": "motorless C1 / optional BNO055 measurement",
                  "execution_scope": report["scope"], "motion_qualified": False},
        config=McapCaptureConfig(mode="append_only", max_raw_lidar_points_per_scan=MAX_NODES))
    connection = imu = None
    started = time.monotonic_ns()
    previous_first_us = previous_receipt_ns = None
    last_progress = started

    def publish(payload, topic):
        hub.publish(payload, topic=topic)
        hub.assert_required_integrity()
        if capture.failed:
            raise RuntimeError("MCAP writer failed")

    try:
        capture.start()
        sdk = library if library is not None else SlamtecLidarLibrary(library_path)
        connection = sdk.open(port, config.driver.baudrate,
            timeout_ms=min(2000, max(1, math.ceil(config.driver.read_timeout_s * 1000))))
        info = connection.info
        report["device"] = {
            "model": info.model, "firmware_version": info.firmware_version,
            "hardware_version": info.hardware_version, "health_status_at_open": info.health_status,
            "serial_number": info.serial_number.hex(), "selected_mode_id": info.selected_mode_id,
            "supported_modes": [asdict(m) for m in info.supported_modes],
            "sdk_ref": SDK_REF, "sdk_abi_version": 2, "sdk_adaptation": SDK_ADAPTATION,
            "port": port,
        }
        if with_imu:
            if open_bus is None:
                from smbus2 import SMBus
                open_bus = SMBus
            imu_config = resolved.runtime.sensor_inputs.imu_device
            imu = NativeBno055Device(open_bus(imu_config.bus_number), imu_config)
            imu.initialize()
            report["imu_config"] = asdict(imu_config)
        publish({"event_type": "sensor_measurement_started", **deepcopy(report)}, "v3.sensor_measurement")
        # Duration starts after device initialization. This is diagnostic I/O,
        # outside a control interpreter, and intentionally has no recovery loop.
        started = last_progress = time.monotonic_ns()
        last_scan_poll_ns = started
        next_imu_ns = started
        while time.monotonic_ns() - started < int(duration_s * 1e9):
            if stop_requested():
                report["operator_stopped"] = True
                break
            poll_started_ns = time.monotonic_ns()
            native = connection.poll(timeout_ms=20)
            now = time.monotonic_ns()
            report["poll_count"] += 1
            report["last_poll_duration_ns"] = now - poll_started_ns
            report["max_poll_duration_ns"] = max(report["max_poll_duration_ns"], now - poll_started_ns)
            report["last_poll_returned_scan"] = native is not None
            report["last_scan_observation_gap_ns"] = now - last_scan_poll_ns
            if now - last_scan_poll_ns > int((config.driver.stale_timeout_s
                    if report["scan_count"] else config.driver.startup_grace_s) * 1e9):
                raise RuntimeError("SDK scan stream/poll stalled; no automatic reconnect")
            if native is not None:
                if previous_first_us is not None and native.first_sample_sdk_us <= previous_first_us:
                    raise RuntimeError("SDK scan clock did not advance; no automatic reconnect")
                if (previous_receipt_ns is not None and native.received_monotonic_ns <= previous_receipt_ns
                        or native.received_monotonic_ns > now):
                    raise RuntimeError("SDK receipt clock invalid")
                if now - native.received_monotonic_ns > int(config.driver.stale_timeout_s * 1e9):
                    raise RuntimeError("SDK returned stale receipt metadata")
                if native.health_status != 0:
                    raise RuntimeError("SDK device health error")
                if previous_receipt_ns is not None:
                    report["max_receipt_gap_ns"] = max(report["max_receipt_gap_ns"],
                        native.received_monotonic_ns - previous_receipt_ns)
                previous_first_us = native.first_sample_sdk_us
                previous_receipt_ns = native.received_monotonic_ns
                report["scan_count"] += 1
                scan = sdk_scan_to_rplidar(native, revision=report["scan_count"], generation=1,
                    timestamp_uncertainty_ns=config.driver.sdk_timestamp_uncertainty_ns)
                shift_ns = native.first_sample_sdk_us * 1000 - scan.scan_start_monotonic_ns
                report["max_nominal_timing_shift_ns"] = max(report["max_nominal_timing_shift_ns"], shift_ns)
                summary = _sector_summary(scan, config)
                summary = {**summary, "driver_metadata": report["device"],
                           "timing_policy": report["timing_policy"], "physical_time_qualified": False,
                           "nominal_timing_shift_ns": shift_ns,
                           "loss_accounting": report["loss_accounting"]}
                # The normal estimate policy remains distinct from physical
                # timestamp qualification, as in production.
                raw = NativeRawLidarSnapshot(scan.revision, scan.captured_monotonic_ns / 1e9,
                    scan.scan_start_monotonic_ns, scan.scan_end_monotonic_ns,
                    scan.measurement_monotonic_ns,
                    "ERROR" if scan.timestamp_uncertainty_ns is None else "OK", scan.points, summary,
                    observed_monotonic_ns=now)
                publish(raw, "v3.raw_lidar")
                valid_count = summary["raw_safety_valid_point_count"]
                report["valid_return_scan_count"] += int(valid_count > 0)
                policy = summary["lidar_safety_evidence"].policy
                report["last_sectors"] = {s.direction: {
                    "valid_samples": s.valid_sample_count,
                    "maximum_gap_deg": s.maximum_angular_gap_deg, "clearance_m": s.clearance_m,
                    "coverage_ok": (s.valid_sample_count >= policy.minimum_valid_samples
                                    and s.maximum_angular_gap_deg <= policy.maximum_angular_gap_deg),
                } for s in summary["lidar_safety_evidence"].sectors}
                last_scan_poll_ns = now
            limit_s = config.driver.stale_timeout_s if report["scan_count"] else config.driver.startup_grace_s
            if now - last_scan_poll_ns > int(limit_s * 1e9):
                raise RuntimeError("SDK scan stream stale; no automatic reconnect")
            if imu is not None and now >= next_imu_ns:
                sample = dict(imu.read_sample(force=True))
                if not imu.sensor_ok or sample["sys_status"] != 5:
                    raise RuntimeError(f"BNO055 fusion not running: {sample}")
                report["imu_sample_count"] += 1
                report["last_imu"] = sample
                publish({"event_type": "imu_sample", "sequence": report["imu_sample_count"],
                         "observed_monotonic_ns": time.monotonic_ns(), **sample}, "v3.sensor_imu")
                next_imu_ns = now + resolved.edges.imu_process.sample_period_ns
            hub.assert_required_integrity()
            if capture.failed:
                raise RuntimeError("MCAP writer failed")
            if now - last_progress >= 1_000_000_000:
                progress(json.dumps({"event": "sensor_progress", "elapsed_s": (now-started)/1e9,
                    "scans": report["scan_count"], "imu_samples": report["imu_sample_count"],
                    "sectors": report["last_sectors"], "imu": report["last_imu"]}, sort_keys=True))
                last_progress = now
        if (report["scan_count"] < 2 or report["valid_return_scan_count"] < 2
                or with_imu and not report["imu_sample_count"]):
            raise RuntimeError("insufficient progressing sensor data")
        if not report["operator_stopped"]:
            report["status"] = "PASS"
    except Exception as exc:
        report["errors"].append(f"{type(exc).__name__}:{exc}")
    finally:
        report["elapsed_s"] = (time.monotonic_ns() - started) / 1e9
        report["observed_scan_rate_hz"] = report["scan_count"] / report["elapsed_s"]
        for device in (imu, connection):
            if device is not None:
                try:
                    device.close()
                except Exception as exc:
                    report["errors"].append(f"close:{type(exc).__name__}:{exc}")
        if report["errors"]:
            report["status"] = "FAIL"
        try:
            publish({"event_type": "sensor_measurement_finished", **deepcopy(report)}, "v3.sensor_measurement")
        except Exception as exc:
            report["errors"].append(f"capture:{type(exc).__name__}:{exc}")
            report["status"] = "FAIL"
        hub.close()
        try:
            result = capture.finish(report["status"])
            report["capture_complete"] = bool(result and result.complete)
            if result is None or not result.complete or result.status != "PASS":
                report["status"] = "FAIL"
                report["errors"].append("MCAP capture did not finalize with complete PASS integrity")
        except Exception as exc:
            report["errors"].append(f"capture-finalize:{type(exc).__name__}:{exc}")
            report["status"] = "FAIL"
        (destination / "measurement.json").write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    return report
