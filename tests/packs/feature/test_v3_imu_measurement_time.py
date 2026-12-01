"""Physical IMU time evidence through acquisition, fusion and exact replay."""
from dataclasses import replace
import json
import threading
from types import SimpleNamespace

import pytest

from rig import ROOT, resolved_config
from test_v3_bno055_imu_backend import Device, _config as backend_config, _sample
from test_v3_process_imu_failure import _run_acquisition
from test_v3_stationary_covariance import _frame
from v3.adapters.bno055_device import NativeBno055Device, NativeBno055DeviceConfig
from v3.adapters.bno055_imu import NativeBno055ImuBackend
from v3.adapters.live_imu import NativeImuConfig, NativeImuSource
from v3.adapters.process_imu_device import ProcessBno055Device
from v3.async_capability import SensorUnavailable
from v3.capture import CaptureSink, payload_sha256
from v3.capture_encoding import encode_value
from v3.composition.full_fake import OfflineMotorSink
from v3.composition.native_control import NativeControlComposition
from v3.contracts import (AcquisitionFrame, DataField, DeviceHealthState,
                          DeviceSample, RejectionReason, TickContext)
from v3.execution import ExecutionRecord
from v3.layers.l2_admission import AdmissionConfig, InputAdmission
from v3.layers.l3_state_estimation import NativeStateEstimator
from v3.replay import _decode_production_value, replay_capture


class RegisterBus:
    def __init__(self, clock):
        self.clock = clock

    def read_i2c_block_data(self, address, register, length):
        self.clock[0] += 37  # burst, distinct from slower status reads
        return [0] * length

    def read_byte_data(self, address, register):
        self.clock[0] += 500
        return {0x35: 255, 0x39: 5, 0x3A: 0}[register]

    def write_byte_data(self, *args):
        pass

    def close(self):
        pass


@pytest.mark.parametrize("latency", (None, 0, 1000))
def test_real_register_burst_retains_read_bounds_without_inventing_sample_latency(latency):
    clock = [2**53 + 101]
    start = clock[0]
    device = NativeBno055Device(RegisterBus(clock),
        NativeBno055DeviceConfig(maximum_sample_latency_ns=latency),
        monotonic_ns=lambda: clock[0])
    device.initialized = device.sensor_ok = True
    sample = device.read_sample_at(start - 1)
    assert sample["read_started_monotonic_ns"] == start
    assert sample["read_completed_monotonic_ns"] == start + 37
    assert clock[0] > sample["read_completed_monotonic_ns"]
    assert sample["captured_monotonic_ns"] == (start - 1 if latency is None else start - latency)
    assert sample["sample_time_qualified"] is (latency is not None)
    assert sample["sample_time_latest_ns"] == (None if latency is None else start + 37)


def _timed_sample(start=990_000_000, end=990_001_000, *, qualified=True):
    return _sample(sys_status=5, captured_monotonic_ns=start, read_started_monotonic_ns=start+100,
        read_completed_monotonic_ns=end, sample_time_qualified=qualified,
        sample_time_latest_ns=end if qualified else None)


def test_integer_physical_time_and_oldest_freshness_survive_backend_source_and_capture():
    start = 2**53 + 101
    source = NativeImuSource(NativeBno055ImuBackend(Device(_timed_sample(start, start+1000)),
        backend_config()), NativeImuConfig("BNO055_IMU", .5, 2))
    snapshot = source.read(TickContext(1, start+2000))
    sample = snapshot.samples[0]
    assert sample.captured_monotonic_ns == start
    assert snapshot.health.state is DeviceHealthState.OK
    restored = _decode_production_value(encode_value(sample), DeviceSample, "sample")
    assert restored == sample
    assert {v.key:v.value for v in sample.values}["sample_time_latest_ns"] == start+1000
    stale = source.read(TickContext(2, start+20_000_001))
    assert stale.health.reason == "IMU_STALE"


@pytest.mark.parametrize("changes", (
    {"sample_time_qualified": None},
    {"read_started_monotonic_ns": None},
    {"read_completed_monotonic_ns": 1},
    {"sample_time_latest_ns": None},
    {"sample_time_latest_ns": True},
    {"captured_monotonic_ns": True},
))
def test_partial_or_malformed_physical_time_cannot_fall_back_to_legacy(changes):
    sample = _timed_sample()
    sample.update(changes)
    source = NativeImuSource(NativeBno055ImuBackend(Device(sample), backend_config()),
                            NativeImuConfig("BNO055_IMU", .5, 2))
    snapshot = source.read(TickContext(1, 1_000_000_000))
    assert snapshot.health.state is DeviceHealthState.FAILED
    assert snapshot.samples == ()


@pytest.mark.parametrize("latency,skew,valid", (
    (None, 0, True), (20_000_000, 1_000_000, True),
    (-1, 0, False), (True, 0, False), (1.5, 0, False),
    (None, -1, False), (None, True, False), (None, 10**12, False),
))
def test_timing_policy_resolves_only_from_explicit_canonical_configuration(latency, skew, valid):
    from test_v3_config_p0_authority import _documents
    from v3.config import ConfigResolver
    hardware, physics, speed_map, control = _documents()
    control["imu"]["maximum_sample_latency_ns"] = latency
    control["layers"]["estimation"]["maximum_wheel_imu_skew_ns"] = skew
    if not valid:
        with pytest.raises(ValueError):
            ConfigResolver.from_documents(hardware, physics, speed_map, control)
        return
    resolved = ConfigResolver.from_documents(hardware, physics, speed_map, control)
    assert resolved.runtime.sensor_inputs.imu_device.maximum_sample_latency_ns == latency
    assert resolved.runtime.composition.live_control.control.estimation.maximum_wheel_imu_skew_ns == skew
    encoded = encode_value(resolved)
    assert _decode_production_value(encoded, type(resolved), "configuration") == resolved


def test_l2_rejects_unclosed_upper_bound_and_ages_from_original_earliest_time():
    backend = NativeBno055ImuBackend(Device(_timed_sample()), backend_config())
    source = NativeImuSource(backend, NativeImuConfig("BNO055_IMU", .5, 2))
    snapshot = source.read(TickContext(1, 1_000_000_000))
    sample = snapshot.samples[0]
    admission = InputAdmission(AdmissionConfig(10_000_000, 0))
    def admit(now, item):
        return admission(AcquisitionFrame(TickContext(1, now), (item,), (snapshot.health,)))
    assert len(admit(1_000_000_000, sample).accepted) == 1
    assert admit(1_000_000_001, sample).rejected[0].reason is RejectionReason.STALE
    future = replace(sample, sequence=2, values=tuple(
        DataField(v.key, 1_000_000_010 if v.key in {"read_completed_monotonic_ns", "sample_time_latest_ns"} else v.value)
        for v in sample.values))
    assert admit(1_000_000_000, future).rejected[0].reason is RejectionReason.TIME_ALIGNMENT_FAILED


def test_owner_ring_preserves_integer_bounds_and_publication_cutoff_without_retimestamp(monkeypatch):
    start = 1_000_050
    state = _run_acquisition(monkeypatch, (_timed_sample(start, start+125),))
    assert not state.failed.value
    # Read through the production proxy, using the acquisition pump's actual
    # shared ring. No bus, JSON, or float timestamps cross this boundary.
    state.process = SimpleNamespace(is_alive=lambda: True)
    state.recoverable = SimpleNamespace(value=False)
    state.sequence_base = 0
    device = object.__new__(ProcessBno055Device)
    device._state, device._process_config = state, SimpleNamespace(history_size=4)
    device._access_lock = threading.Lock()
    device._terminal_error = ""
    device._closed = device._recovering = False
    device._cached = None
    with pytest.raises(SensorUnavailable):
        device.read_sample_at(state.times[1]-1)
    first = device.read_sample_at(state.times[1])
    later = device.read_sample_at(state.times[1]+1000)
    assert later == first
    assert first["captured_monotonic_ns"] == start
    assert first["read_started_monotonic_ns"] == start+100
    assert first["sample_time_latest_ns"] == start+125
    # Even a contended publication lock cannot make a newer cached completion
    # visible to an earlier cutoff whose acquisition time is already in range.
    state.lock.acquire()
    try:
        with pytest.raises(SensorUnavailable):
            device.read_sample_at(state.times[1]-1)
    finally:
        state.lock.release()


@pytest.mark.parametrize("changes", (
    {"read_completed_monotonic_ns": 1_000_025},
    {"read_completed_monotonic_ns": 1_000_500, "sample_time_latest_ns": 1_000_500},
    {"sample_time_qualified": False},
    {"sample_time_latest_ns": True},
))
def test_invalid_owner_time_is_terminal_and_never_publishes_a_measurement(monkeypatch, changes):
    sample = _timed_sample(1_000_050, 1_000_175)
    sample.update(changes)
    state = _run_acquisition(monkeypatch, (sample,))
    assert state.failed.value and state.sequence.value == 0
    assert list(state.times) == [0]*len(state.times)


def _joint_frame(tick, *, qualified=True, shift=0, speed=.2, omega=.001):
    frame = _frame(tick, speed_mps=speed, omega_rad_s=omega)
    wheel, heading = frame.accepted
    ns = frame.context.monotonic_ns
    wheel = replace(wheel, values=wheel.values + tuple(DataField(key, value)
        for side in ("left", "right") for key, value in (
            (f"{side}_estimation_timebase", "GPIO_EDGE_HISTORY"),
            (f"{side}_estimation_start_edge_timestamp_ns", ns-20_000_000),
            (f"{side}_estimation_end_edge_timestamp_ns", ns),
        )))
    heading = replace(heading, captured_monotonic_ns=ns-1_000_000+shift,
        values=heading.values + (
            DataField("sample_time_qualified", qualified),
            DataField("sample_time_latest_ns", ns+shift if qualified else None),
            DataField("read_started_monotonic_ns", ns-500_000+shift),
            DataField("read_completed_monotonic_ns", ns+shift),
        ))
    return replace(frame, accepted=(wheel, heading))


def test_joint_stationary_bias_and_hold_require_contained_qualified_time_and_revoke_on_loss():
    cfg = resolved_config().runtime.composition.live_control.control.estimation
    estimator = NativeStateEstimator(cfg)
    estimator(_joint_frame(0, speed=0.))
    initial = estimator.checkpoint().local_filter
    estimator(_joint_frame(1, speed=0.))
    qualified = estimator.checkpoint().local_filter
    assert qualified.state[4] != initial.state[4]  # stationary gyro-bias adaptation
    assert qualified.stationary_until_ns is not None
    unknown = _joint_frame(2, speed=0., qualified=False)
    # A new unqualified IMU sample must also revoke an existing hold while the
    # ordinary asynchronous wheel producer has no new event on this tick.
    estimator(replace(unknown, accepted=unknown.accepted[1:]))
    lost = estimator.checkpoint().local_filter
    assert lost.state[4] == qualified.state[4]
    assert lost.stationary_until_ns is None
    # The independent gyro and cumulative-count paths continue through loss.
    result = estimator(_joint_frame(3, speed=.2, qualified=False))
    assert result.local_pose.x_m > 0 and result.local_omega_rad_s > 0


@pytest.mark.parametrize("qualified,expected_velocity", ((True,.5), (False,.35)))
def test_wheel_cross_check_cannot_use_unqualified_gyro_time(qualified, expected_velocity):
    cfg = resolved_config().runtime.composition.live_control.control.estimation
    f = _joint_frame(0, qualified=qualified)
    wheel, heading = f.accepted
    wheel = replace(wheel, values=tuple(DataField(v.key, .5 if v.key=="right_mps" else v.value)
                                       for v in wheel.values))
    estimate = NativeStateEstimator(cfg)(replace(f, accepted=(wheel, heading)))
    assert estimate.v_mps == pytest.approx(expected_velocity)


def test_qualified_imu_cannot_invent_host_time_for_mcu_velocity_windows():
    from test_pico_encoder_boundary import source, admitted, feedback
    src, _ = source(feedback(right_speed_um_s=500_000))
    cfg = resolved_config().runtime.composition.live_control.control.estimation
    f = admitted(src, 0)
    wheel, _ = f.accepted
    _, heading = _joint_frame(0).accepted
    heading = replace(heading, captured_monotonic_ns=f.context.monotonic_ns-1_000_000,
        values=tuple(DataField(v.key,
            f.context.monotonic_ns if v.key in {"sample_time_latest_ns", "read_completed_monotonic_ns"}
            else f.context.monotonic_ns-500_000 if v.key=="read_started_monotonic_ns" else v.value)
            for v in heading.values))
    estimator = NativeStateEstimator(cfg)
    result = estimator(replace(f, accepted=(wheel, heading)))
    assert result.v_mps == pytest.approx(.35)  # No false straight-wheel cross-check.
    assert estimator.checkpoint().local_filter.encoder_anchor.mcu_capture_us == wheel.mcu_wheel.capture_us


@pytest.mark.parametrize("shift,skew,allowed", ((0,0,True), (-20_000_000,0,False),
    (-20_000_000,1_000_000,True), (-20_000_001,1_000_000,False)))
def test_full_possible_imu_interval_must_fit_both_original_wheel_windows(shift, skew, allowed):
    cfg = replace(resolved_config().runtime.composition.live_control.control.estimation,
                  maximum_wheel_imu_skew_ns=skew)
    estimator = NativeStateEstimator(cfg)
    estimator(_joint_frame(0, speed=0., shift=shift))
    result = estimator.checkpoint().local_filter
    assert (result.stationary_until_ns is not None) is allowed


@pytest.mark.parametrize("servo", (False, True))
def test_full_v3_time_evidence_checkpoint_repeated_replay_and_tamper_detection(tmp_path, servo):
    from test_nav2_control_integration import _config, _inputs, _guidance
    from v3.layers.l11_servo_control import WheelServoConfig
    cfg = _config()
    if servo:
        cfg = replace(cfg, servo_control=WheelServoConfig(cfg.operational_constraints.wheel_limits,100_000_000))
    control = NativeControlComposition(OfflineMotorSink(), cfg)
    sink = CaptureSink("imu-time", configuration={"production_control": cfg})
    restored = guidance = None
    try:
        for tick in range(13):
            inputs = _inputs(cfg, tick, guidance)
            originals = {s.kind:s for s in inputs.raw_devices.samples}
            timed = _joint_frame(tick, speed=0., qualified=tick < 7)
            replacements = {o.kind:replace(originals[o.kind],
                captured_monotonic_ns=o.captured_monotonic_ns, values=o.values)
                for o in timed.accepted}
            samples = tuple(replacements.get(s.kind,s) for s in inputs.raw_devices.samples)
            inputs = control.close_inputs(replace(inputs,raw_devices=replace(inputs.raw_devices,samples=samples)))
            result = control.run_tick(inputs)
            if restored is not None:
                assert restored.run_tick(inputs) == result
            if tick == 0:
                guidance = _guidance(control._navigation.pending_navigation_request)
            sink.write(ExecutionRecord(inputs,result))
            if tick == 5:
                restored = NativeControlComposition(OfflineMotorSink(),cfg)
                restored.restore(control.checkpoint())
    finally:
        control.close()
        if restored is not None:
            restored.close()
    capture = sink.finalize("PASS",tmp_path/"imu-time.json")
    replay = replay_capture(capture, project_root=ROOT)
    assert replay["status"] == "MATCH", replay["diagnostics"]
    assert replay["determinism"]["repeated_trace_match"]
    payload = json.loads(capture.read_text())
    for row in payload["ticks"]:
        for sample in row["inputs"]["raw_devices"]["samples"]:
            if sample["kind"] == "ekf_heading":
                for value in sample["values"]:
                    if value["key"] == "sample_time_qualified":
                        value["value"] = False
    payload["capture_sha256"] = payload_sha256(payload)
    bad = tmp_path/"changed-time.json"
    bad.write_text(json.dumps(payload))
    assert replay_capture(bad, project_root=ROOT)["status"] != "MATCH"
