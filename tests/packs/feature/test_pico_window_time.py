"""Conservative original MCU windows across closure, fusion and replay."""
from dataclasses import replace
import random

import pytest

from rig import resolved_config
from test_pico_encoder_boundary import source, read, admitted, feedback
from v3.adapters.pico_drive import ClockInterval, MappingUnavailable
from v3.adapters.pico_drive_control import PicoControlSession
from v3.capture import encode_value
from v3.contracts import ContractValidationError, DataField
from v3.layers.l3_state_estimation import NativeStateEstimator
from v3.replay import _decode_production_value


@pytest.mark.parametrize('rate_ppm', (-100, -20, 0, 20, 100))
def test_historical_window_bounds_cover_independent_asymmetric_clock_oracle(rate_ppm):
    rng = random.Random(681)
    clock = ClockInterval(drift_ppm=100)
    mcu = lambda ns: ns+3_000_000_000+ns*rate_ppm//1_000_000
    for i in range(25):
        sent = 2_000_000_000+i*50_000_000
        outward, inward = rng.randrange(1000, 150000), rng.randrange(1000, 150000)
        received = sent+outward+inward
        clock.observe(sent, mcu(sent+outward)//1000, mcu(sent+outward)//1000, received)
        capture = received+1_000_000
        receipt = capture+100_000
        capture_us = mcu(capture)//1000
        closed = clock.measurement_bounds(capture_us, receipt_ns=receipt,
            now_ns=receipt, maximum_age_ns=100_000_000)
        for age in (0, 999, 40_000_000, 160_000_000, 500_000_000):
            actual = capture-age
            lo, hi = clock.historical_bounds(mcu(actual)//1000,
                capture_us=capture_us, capture_bounds=closed)
            assert lo <= actual <= hi <= closed[1]


def test_historical_mapping_failure_does_not_invent_young_endpoint():
    clock = ClockInterval(drift_ppm=10_000, maximum_uncertainty_ns=100_000)
    for stamp, capture, bounds in ((1, 200_000, (1_000,2_000)),
            (100_001,100_000,(1_000_000,1_000_100)),
            (1,100_000,(1_000_000_000,1_000_001_000))):
        with pytest.raises(MappingUnavailable):
            clock.historical_bounds(stamp,capture_us=capture,capture_bounds=bounds)


def closed_observation(tick=0, **changes):
    original = feedback(tick, **changes)
    session = PicoControlSession(b'12345678', b'\1'+bytes(31), session_id=456)
    capture_ns = original.feedback.capture_us*1000
    session.clock.observe(capture_ns-20_000_000,
        original.feedback.capture_us-19_950,
        original.feedback.capture_us-19_940, capture_ns-19_850_000)
    session.feedback, session.receipt_ns = original.feedback, original.receipt_ns
    session.epoch, session.state = original.feedback.arm_epoch, original.feedback.state
    session._close_observation(original.receipt_ns)
    return session, session.observation


def test_owner_closes_old_endpoints_source_preserves_them_and_sync_never_retimes_cache():
    session, o = closed_observation(left_window_start_us=840_000)
    assert o.left_window_host_ns is not None
    assert o.left_window_host_ns[1] < o.earliest_capture_ns-100_000_000
    src, cache = source(o)
    sample = read(src).samples[0]
    m = sample.mcu_wheel
    assert m.left_window_host_ns == o.left_window_host_ns
    assert m.right_window_host_ns == o.right_window_host_ns
    assert _decode_production_value(encode_value(sample), type(sample), 'sample') == sample
    session.clock.observe(1_001_100_000,1_001_150,1_001_160,1_001_250_000)
    assert session.latest(1_002_000_000) is o
    assert read(src,1).samples[0] == sample


@pytest.mark.parametrize('bounds', ((True,2,3,4), (1,2,3), (4,3,2,1),
    (-1,2,3,4), (1,2,3,2_000_000_000)))
def test_partial_or_impossible_host_window_cannot_enter_typed_input(bounds):
    _, o = closed_observation()
    src, _ = source(o)
    m = read(src).samples[0].mcu_wheel
    with pytest.raises(ContractValidationError):
        replace(m,left_window_host_ns=bounds)


def joint_frame(o, *, imu_start, imu_end):
    src, _ = source(o)
    frame = admitted(src,0)
    wheel, heading = frame.accepted
    heading = replace(heading,captured_monotonic_ns=imu_start,
        values=heading.values+(
            DataField('sample_time_qualified',True),
            DataField('sample_time_latest_ns',imu_end),
            DataField('read_started_monotonic_ns',imu_start),
            DataField('read_completed_monotonic_ns',imu_end)))
    return replace(frame,accepted=(wheel,heading))


@pytest.mark.parametrize('case', ('contained','start_uncertain','end_uncertain','right_mismatch','unknown'))
def test_joint_fusion_uses_guaranteed_intersection_of_both_original_mcu_windows(case):
    _, o = closed_observation(right_speed_um_s=500_000)
    ls = max(o.left_window_host_ns[1],o.right_window_host_ns[1])
    ee = min(o.left_window_host_ns[2],o.right_window_host_ns[2])
    start,end = ls,ee
    if case=='start_uncertain': start-=1
    elif case=='end_uncertain': end+=1
    elif case=='right_mismatch':
        o=replace(o,right_window_host_ns=(ls+1,ls+2,ee,ee+1))
    elif case=='unknown': o=replace(o,left_window_host_ns=None)
    frame=joint_frame(o,imu_start=start,imu_end=end)
    cfg=resolved_config().runtime.composition.live_control.control.estimation
    estimate=NativeStateEstimator(cfg)(frame)
    assert estimate.v_mps==pytest.approx(.5 if case=='contained' else .35)


def test_legacy_mcu_input_keeps_absent_window_encoding_and_cannot_qualify_new_imu_time():
    src,_=source()
    sample=read(src).samples[0]
    encoded=encode_value(sample)
    assert 'left_window_host_ns' not in encoded['mcu_wheel']
    assert _decode_production_value(encoded,type(sample),'sample')==sample


def test_full_v3_mapped_mcu_joint_time_checkpoint_replay_and_tamper(tmp_path):
    import json
    from rig import ROOT
    from test_nav2_control_integration import _config, _inputs, _guidance
    from v3.capture import CaptureSink, payload_sha256
    from v3.composition.full_fake import OfflineMotorSink
    from v3.composition.native_control import NativeControlComposition
    from v3.execution import ExecutionRecord
    from v3.replay import replay_capture
    cfg=_config()
    control=NativeControlComposition(OfflineMotorSink(),cfg)
    capture=CaptureSink('mcu-joint-time',configuration={'production_control':cfg})
    guidance=restored=None
    try:
        for tick in range(13):
            inputs=_inputs(cfg,tick,guidance)
            _,o=closed_observation(tick,right_speed_um_s=500_000)
            # Fixture ticks close 2 ms earlier than the encoder boundary helper.
            o=replace(o,receipt_ns=o.receipt_ns-2_000_000,
                earliest_capture_ns=o.earliest_capture_ns-2_000_000,
                latest_capture_ns=o.latest_capture_ns-2_000_000,
                left_window_host_ns=tuple(t-2_000_000 for t in o.left_window_host_ns),
                right_window_host_ns=tuple(t-2_000_000 for t in o.right_window_host_ns))
            src,_=source(o)
            wheel=replace(src.read(inputs.context).samples[0],device_id='WHEEL_ENCODERS')
            originals={s.kind:s for s in inputs.raw_devices.samples}
            heading=originals['ekf_heading']
            lo,hi=o.left_window_host_ns[1],o.left_window_host_ns[2]
            heading=replace(heading,captured_monotonic_ns=lo,values=heading.values+(
                DataField('sample_time_qualified',True),DataField('sample_time_latest_ns',hi),
                DataField('read_started_monotonic_ns',lo),DataField('read_completed_monotonic_ns',hi)))
            samples=tuple(wheel if s.kind=='wheel_velocity' else heading if s.kind=='ekf_heading' else s
                          for s in inputs.raw_devices.samples)
            inputs=control.close_inputs(replace(inputs,raw_devices=replace(inputs.raw_devices,samples=samples)))
            result=control.run_tick(inputs)
            assert result.trace.fault_layer is None
            if tick==0:
                layers={row.layer:row.output for row in result.trace.layers}
                assert layers['L3'].v_mps==pytest.approx(.5)
                guidance=_guidance(control._navigation.pending_navigation_request)
            if restored is not None: assert restored.run_tick(inputs)==result
            capture.write(ExecutionRecord(inputs,result))
            if tick==5:
                restored=NativeControlComposition(OfflineMotorSink(),cfg)
                restored.restore(control.checkpoint())
    finally:
        control.close()
        if restored is not None: restored.close()
    path=capture.finalize('PASS',tmp_path/'capture.json')
    result=replay_capture(path,project_root=ROOT)
    assert result['status']=='MATCH',result['diagnostics']
    assert result['determinism']['repeated_trace_match']
    payload=json.loads(path.read_text())
    for row in payload['ticks']:
        for sample in row['inputs']['raw_devices']['samples']:
            if sample['kind']=='wheel_velocity':
                sample['mcu_wheel'].pop('left_window_host_ns')
    payload['capture_sha256']=payload_sha256(payload)
    bad=tmp_path/'missing-window.json'
    bad.write_text(json.dumps(payload))
    assert replay_capture(bad,project_root=ROOT)['status']!='MATCH'
