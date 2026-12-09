"""Original ray-time/coverage authority through the production safety boundary."""
from dataclasses import replace
import json
import math
import pickle
from types import SimpleNamespace

import pytest

from rig import ROOT, resolved_config
from v3.adapters.latest_lidar import NativeLatestLidarBackend, LatestLidarBackendConfig
from v3.adapters.live_lidar import NativeLidarConfig, NativeLidarSource
from v3.adapters.native_lidar_port import NativeRawLidarSnapshot, _sector_summary
from v3.adapters.process_lidar_port import _wire_raw, _wire_control_raw, _unwire_raw
from v3.adapters.rplidar_c1 import RplidarPoint, RplidarScan
from v3.capture import CaptureSink, payload_sha256
from v3.capture_encoding import encode_raw_lidar_snapshot, encode_value
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import NativeControlComposition
from v3.contracts import (ActuatorRequest, DataField, DeviceSample, LifecycleState,
                         MotionValidity, SafetyDecision, TickContext, WheelServoTarget)
from v3.contracts.lidar import LidarCoveragePolicy, LidarSafetyEvidence
from v3.execution import ExecutionRecord
from v3.layers.l11_servo_control import WheelServoConfig
from v3.layers.l12_safety_final import FinalSafetyGate
from v3.replay import _decode_production_value, replay_capture, V3ReplayError


START, END, NOW = 2_000_000_000, 2_100_000_000, 2_110_000_000


def _scan(*, start=START, end=END, sequence=7, uncertainty=1_000_000):
    # Acquisition order deliberately starts at 280 degrees, not the rebin origin.
    angles = tuple(float((280 + i * 10) % 360) for i in range(36))
    return RplidarScan(sequence, end, start, end, start + (end-start)//2,
        tuple(RplidarPoint(a, 2., 20, measurement_monotonic_ns=start+i*(end-start)//36)
              for i, a in enumerate(angles)), time_source="MEASUREMENT_MONOTONIC",
        timestamp_uncertainty_ns=uncertainty, generation=3)


def _config():
    resolved = resolved_config()
    policy = LidarCoveragePolicy()
    return (replace(resolved.lidar, directional_policy=policy),
            replace(resolved.runtime.composition.live_control.control.lidar_safety, directional_policy=policy))


def _sample(scan, port_config=None):
    summary = _sector_summary(scan, port_config or _config()[0])
    values = tuple(DataField(key, summary[key]) for key in (
        "clearance_basis", "front_clearance_m", "rear_clearance_m", "left_clearance_m", "right_clearance_m",
        "front_observation_count", "rear_observation_count", "left_observation_count", "right_observation_count"))
    return DeviceSample("RPLIDAR_C1", "lidar_safety_clearance", scan.revision,
        scan.measurement_monotonic_ns, (DataField("age_ns", 0), *values),
        lidar_safety=summary["lidar_safety_evidence"])


def _final(sample, *, now=NOW, left=.2, right=.2, servo=False, config=None):
    ctx = TickContext(1, now)
    request = ActuatorRequest(ctx, left, right)
    if servo:
        target = WheelServoTarget(left, right, now, now+40_000_000,
            MotionValidity(ctx, now+50_000_000, "R2B4_ODOM_LOCAL", "VELOCITY"))
        request = ActuatorRequest(ctx, None, None, wheel_servo=target)
    writer = OfflineMotorSink()
    result = FinalSafetyGate(writer, config or _config()[1], servo_targets=servo).finalize(
        ctx, request, (), LifecycleState.ACTIVE, None, (sample,))
    assert writer.writes == (result,)
    if not result.enabled:
        assert result.left_output == result.right_output == 0.
    return result


@pytest.mark.parametrize("servo", (False, True))
def test_fresh_qualified_ray_coverage_allows_both_typed_actuator_modes(servo):
    assert _final(_sample(_scan()), servo=servo).safety_decision is SafetyDecision.ALLOW


@pytest.mark.parametrize("servo", (False, True))
def test_relevant_oldest_ray_and_uncertainty_override_a_fresh_midpoint(servo):
    # Front contains the first ray (280 degrees); rear's oldest ray is later.
    sample = _sample(_scan())
    cfg = replace(_config()[1], maximum_sample_age_ns=100_000_000)
    assert NOW-sample.captured_monotonic_ns < cfg.maximum_sample_age_ns
    assert _final(sample, config=cfg, servo=servo).reason == "LIDAR_SAFETY_STALE"
    assert _final(sample, config=cfg, left=-.2, right=-.2, servo=servo).enabled
    # Same immutable snapshot naturally grows older on subsequent decisions.
    fresh = replace(cfg, maximum_sample_age_ns=111_000_000)
    assert _final(sample, config=fresh).enabled
    assert _final(sample, config=fresh, now=NOW+1).reason == "LIDAR_SAFETY_STALE"


@pytest.mark.parametrize("problem", ("uncertainty", "ray_time", "receipt", "future"))
def test_missing_or_unqualified_time_never_falls_back_to_midpoint(problem):
    scan = _scan()
    if problem == "uncertainty": scan = replace(scan, timestamp_uncertainty_ns=None)
    elif problem == "ray_time":
        scan = replace(scan, points=(replace(scan.points[0], measurement_monotonic_ns=None), *scan.points[1:]))
    elif problem == "receipt": scan = replace(scan, time_source="HOST_PACKET_RECEIPT")
    sample = _sample(scan)
    # Even a legacy-config consumer must honor typed evidence when present.
    legacy = replace(_config()[1], directional_policy=None)
    result = _final(sample, config=legacy, now=END-1 if problem == "future" else NOW)
    assert result.reason == ("LIDAR_SAFETY_TIME_INVALID" if problem == "future" else "LIDAR_SAFETY_TIME_UNBOUNDED")


@pytest.mark.parametrize("problem", ("gap", "quality", "range", "duplicate", "boundary"))
def test_point_count_alone_does_not_authorize_uncovered_directions(problem):
    scan = _scan()
    if problem == "gap":
        scan = replace(scan, points=tuple(p for p in scan.points if p.angle_deg not in (0., 10.)))
    elif problem in {"quality", "range"}:
        scan = replace(scan, points=tuple(replace(p, **({"quality":0} if problem == "quality" else {"distance_m":0.}))
            if p.angle_deg in (0., 10.) else p for p in scan.points))
    elif problem == "duplicate":
        scan = replace(scan, points=tuple(replace(p, angle_deg=0.) for p in scan.points))
    else:
        # A dense middle patch still leaves the hemisphere's boundary unseen.
        scan = replace(scan, points=tuple(p for p in scan.points if p.angle_deg in (350., 0., 10.)))
    sample = _sample(scan)
    assert sample.lidar_safety.sectors[0].valid_sample_count > 0
    assert _final(sample).reason == "LIDAR_SAFETY_COVERAGE_INSUFFICIENT"


def test_only_relevant_time_is_required_but_turns_cover_all_four_hemispheres():
    scan = _scan()
    scan = replace(scan, points=tuple(replace(p, measurement_monotonic_ns=None)
        if p.angle_deg == 180. else p for p in scan.points))
    sample = _sample(scan)
    assert _final(sample).enabled
    assert _final(sample, left=-.2, right=-.2).reason == "LIDAR_SAFETY_TIME_UNBOUNDED"
    assert _final(sample, left=.2, right=.3).reason == "LIDAR_SAFETY_TIME_UNBOUNDED"


def test_offset_body_corner_obstacle_is_not_hidden_by_coverage_partition():
    scan = _scan()
    cfg = _config()[0]
    x, y = .27-cfg.matcher.lidar_x_offset_m, .279
    point = RplidarPoint(math.degrees(math.atan2(-y, x)) % 360, math.hypot(x, y), 20,
                        measurement_monotonic_ns=END)
    sample = _sample(replace(scan, points=(*scan.points, point)))
    # This point is 10 cm from the body corner. Exercise the coverage geometry
    # with that explicit margin, independently of live hobby-robot tuning.
    safety = replace(_config()[1], minimum_clearance_m=.10)
    assert _final(sample, config=safety).reason == "LIDAR_CLEARANCE_LOW"


def test_external_sensor_origin_is_rejected_instead_of_assuming_hemisphere_coverage():
    cfg = _config()[0]
    cfg = replace(cfg, matcher=replace(cfg.matcher, lidar_x_offset_m=1.))
    with pytest.raises(ValueError, match="inside the body"):
        _sample(_scan(), cfg)


@pytest.mark.parametrize("change", ("sequence", "midpoint", "count", "clearance", "version", "time_order"))
def test_lineage_and_typed_scalar_disagreement_cannot_cross_the_boundary(change):
    scan, sample = _scan(), _sample(_scan())
    with pytest.raises(ValueError):
        if change == "sequence": replace(sample, sequence=sample.sequence+1)
        elif change == "midpoint": replace(sample, captured_monotonic_ns=END)
        elif change in {"count", "clearance"}:
            key = "front_observation_count" if change == "count" else "front_clearance_m"
            replace(sample, values=tuple(replace(f, value=1) if f.key == key else f for f in sample.values))
        elif change == "version": replace(sample.lidar_safety, contract="UNKNOWN")
        else: replace(scan, points=tuple(reversed(scan.points)))


def test_required_evidence_and_policy_cannot_be_removed_or_weakened():
    sample = _sample(_scan())
    assert _final(replace(sample, lidar_safety=None)).reason == "LIDAR_SAFETY_EVIDENCE_MISSING"
    weaker = replace(sample.lidar_safety, policy=replace(sample.lidar_safety.policy, maximum_angular_gap_deg=100.))
    assert _final(replace(sample, lidar_safety=weaker)).reason == "LIDAR_SAFETY_INVALID"


def test_original_order_ray_times_and_bounded_evidence_survive_process_and_raw_capture():
    scan = _scan()
    summary = _sector_summary(scan, _config()[0])
    raw = NativeRawLidarSnapshot(scan.revision, END/1e9, START, END,
        scan.measurement_monotonic_ns, "OK", scan.points, summary)
    restored = _unwire_raw(pickle.loads(pickle.dumps(_wire_raw(raw))))
    assert restored.raw_scan == scan.points
    compact = _unwire_raw(pickle.loads(pickle.dumps(_wire_control_raw(raw,
        minimum_range_m=.08, maximum_range_m=6., maximum_points=2))))
    assert len(compact.raw_scan) == 2
    assert compact.summary["lidar_safety_evidence"] == summary["lidar_safety_evidence"]
    encoded = encode_raw_lidar_snapshot(restored, point_limit=100)
    assert encoded["point_measurement_monotonic_ns"] == [p.measurement_monotonic_ns for p in scan.points]
    assert encoded["point_received_monotonic_ns"] == [None]*len(scan.points)
    assert encoded["points"] == [[p.angle_deg,p.distance_m,p.quality] for p in scan.points]
    sample = _sample(scan)
    assert _decode_production_value(encode_value(sample), DeviceSample, "sample") == sample
    bad = encode_value(sample)
    bad["lidar_safety"]["contract"] = "UNKNOWN"
    with pytest.raises(V3ReplayError): _decode_production_value(bad, DeviceSample, "sample")


def test_native_backend_source_repeats_original_evidence_without_refreshing_ray_age():
    scan = _scan()
    summary = _sector_summary(scan, _config()[0])
    raw = NativeRawLidarSnapshot(scan.revision, END/1e9, START, END,
        scan.measurement_monotonic_ns, "OK", scan.points, summary)
    closed = _unwire_raw(pickle.loads(pickle.dumps(_wire_control_raw(raw,
        minimum_range_m=.08, maximum_range_m=6., maximum_points=2))))
    backend_config = LatestLidarBackendConfig(maximum_result_age_ns=250_000_000)
    status = dict(running=True, driver_connected=True, matcher_process_alive=False)
    port = SimpleNamespace(get_raw_scan_snapshot=lambda:closed, get_matcher_result=lambda:None,
                           get_runtime_status=lambda:status, stop=lambda:None)
    source = NativeLidarSource(NativeLatestLidarBackend(port, backend_config),
        NativeLidarConfig("RPLIDAR_C1", .5, 250_000_000))
    first = source.read(TickContext(1,NOW))
    second = source.read(TickContext(2,NOW+20_000_000))
    a = next(s for s in first.samples if s.kind == "lidar_safety_clearance")
    b = next(s for s in second.samples if s.kind == a.kind)
    assert a.lidar_safety is b.lidar_safety is closed.summary["lidar_safety_evidence"]
    assert a.sequence == b.sequence == scan.revision
    assert a.captured_monotonic_ns == b.captured_monotonic_ns == scan.measurement_monotonic_ns
    safety = replace(_config()[1], maximum_sample_age_ns=250_000_000)
    assert _final(a, config=safety).enabled
    assert _final(b, now=NOW+200_000_000, config=safety).reason == "LIDAR_SAFETY_STALE"


@pytest.mark.parametrize("servo", (False, True))
def test_full_v3_directional_evidence_checkpoint_exact_replay_and_missing_evidence(tmp_path, servo):
    from test_nav2_control_integration import _config as control_config, _inputs, _guidance
    cfg = control_config()
    cfg = replace(cfg, lidar_safety=replace(cfg.lidar_safety, directional_policy=LidarCoveragePolicy()))
    if servo:
        cfg = replace(cfg, servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,100_000_000))
    writer = OfflineMotorSink()
    control = NativeControlComposition(writer, cfg)
    sink = CaptureSink("directional-safety", configuration={"production_control":cfg})
    guidance = restored = None
    moving = 0
    try:
        for tick in range(13):
            inputs = _inputs(cfg, tick, guidance)
            now = inputs.context.monotonic_ns
            sample = _sample(_scan(start=now-120_000_000, end=now-20_000_000, sequence=tick+1))
            if tick == 7:
                # Dense but stale rays: fresh receipt/midpoint must not refresh them.
                sample = _sample(_scan(start=now-350_000_000, end=now-20_000_000, sequence=tick+1))
            samples = tuple(s for s in inputs.raw_devices.samples if s.kind != sample.kind)+(sample,)
            inputs = control.close_inputs(replace(inputs,raw_devices=replace(inputs.raw_devices,samples=samples)))
            result = control.run_tick(inputs)
            if restored is not None: assert restored.run_tick(inputs) == result
            final = result.final_actuation
            if final.enabled:
                moving += bool(final.wheel_servo.left_mps or final.wheel_servo.right_mps) if servo else bool(final.left_output or final.right_output)
            if tick == 0: guidance = _guidance(control._navigation.pending_navigation_request)
            if tick == 7: assert final.reason == "LIDAR_SAFETY_STALE"
            sink.write(ExecutionRecord(inputs,result))
            if tick == 5:
                restored = NativeControlComposition(OfflineMotorSink(),cfg)
                restored.restore(control.checkpoint())
        assert moving > 0 and len(writer.writes) == 13
    finally:
        control.close()
        if restored is not None: restored.close()
    capture = sink.finalize("PASS",tmp_path/"directional.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]
    assert replay["determinism"]["repeated_trace_match"]
    payload = json.loads(capture.read_text())
    for row in payload["ticks"]:
        for sample in row["inputs"]["raw_devices"]["samples"]:
            sample.pop("lidar_safety", None)
    payload["capture_sha256"] = payload_sha256(payload)
    bad = tmp_path/"missing-evidence.json"
    bad.write_text(json.dumps(payload))
    assert replay_capture(bad, project_root=ROOT)["status"] != "MATCH"
