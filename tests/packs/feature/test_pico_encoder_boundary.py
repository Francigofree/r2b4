"""MCU evidence -> closed L0/L2 -> original-time L3, without hardware."""
from dataclasses import replace

import pytest

from rig import resolved_config
from test_v3_dual_frame_localization import observation
from v3.adapters.live_encoder import NativeEncoderSource
from v3.adapters.live_inputs import NativeLiveInputReader
from v3.adapters.pico_drive import HEALTHY, LEFT_VELOCITY, RIGHT_VELOCITY, GRAY_MONITOR, ProtocolFault
from v3.adapters.pico_drive_control import ControlFeedback, ControlObservation
from v3.adapters.pico_encoder import PicoEncoderConfig, PicoEncoderSource
from v3.capture import encode_value
from v3.contracts import AdmittedFrame, ContractValidationError, DataField, DeviceHealthState, DeviceSample, TickContext
from v3.layers.l1_acquisition import acquire
from v3.layers.l2_admission import AdmissionConfig, InputAdmission
from v3.layers.l3_state_estimation import NativeEstimatorStateCheckpoint, NativeStateEstimator
from v3.replay import _decode_production_value


def encoder_config():
    return PicoEncoderConfig('ENCODER', b'12345678', b'\1'+bytes(31), 123, 456,
        3, 37, 124, 1_000_000_000, 1_000_000_000, 1.5)


def feedback(tick=0, **changes):
    capture = 1_000_000 + tick*20_000
    f = ControlFeedback(sequence=tick+1, boot_id=123, session_id=456,
        capture_us=capture, applied_sequence=0, arm_epoch=2,
        left_count=tick*4, right_count=tick*4,
        left_edge_us=capture-1_000, right_edge_us=capture-1_000,
        left_speed_um_s=200_000, right_speed_um_s=200_000,
        flags=HEALTHY|LEFT_VELOCITY|RIGHT_VELOCITY|GRAY_MONITOR, state=0, fault=0,
        config_revision=3, config_crc32=37, config_length=124,
        left_window_start_us=capture-11_000, left_window_end_us=capture-1_000,
        right_window_start_us=capture-11_000, right_window_end_us=capture-1_000,
        left_uncertainty_um_s=100_000, right_uncertainty_um_s=100_000,
        measurement_metadata=True)
    f = replace(f, **changes)
    return ControlObservation(f, capture*1000+1_000_000, capture*1000-100_000,
        capture*1000+100_000, 1, True, True)


def source(o=None):
    cache = [feedback() if o is None else o]
    return PicoEncoderSource(encoder_config(), lambda now: cache[0]), cache


def read(src, tick=0, now=None):
    return src.read(TickContext(tick, 1_002_000_000+20_000_000*tick if now is None else now))


def admitted(src, tick):
    snapshot = read(src, tick)
    s = snapshot.samples[0]
    heading = observation('ekf_heading', tick, snapshot.context.monotonic_ns,
        yaw_rad=0., omega_rad_s=0., confidence=1., omega_confidence=1.)
    from v3.contracts import Observation
    wheel = Observation(s.kind, s.device_id, s.sequence, s.captured_monotonic_ns, s.values, s.mcu_wheel)
    return AdmittedFrame(snapshot.context, (wheel, heading), ())


def test_original_mcu_authority_survives_actual_l0_l1_l2_closure_and_capture():
    src, cache = source()
    assert isinstance(src, NativeEncoderSource)
    reader = NativeLiveInputReader((src,))
    context = TickContext(0, 1_002_000_000)
    raw = reader.read(context)
    admitted = InputAdmission(AdmissionConfig(100_000_000, 0))(acquire(raw))
    m = admitted.accepted[0].mcu_wheel
    assert m == raw.samples[0].mcu_wheel
    assert m.capture_us == 1_000_000
    assert admitted.accepted[0].captured_monotonic_ns == 999_900_000
    assert m.receipt_ns == 1_001_000_000
    assert (m.boot_id, m.session_id, m.config_revision, m.config_crc32, m.mapping_revision) == (123,456,3,37,1)
    assert m.config_confirmed and m.post_commit_baseline and m.state == 0
    assert _decode_production_value(encode_value(raw), type(raw), 'input') == raw
    assert _decode_production_value(encode_value(admitted), type(admitted), 'admitted') == admitted
    assert src.integrity_snapshot().measurement_valid
    assert src.capability_snapshot(context.monotonic_ns).source_monotonic_ns == m.earliest_capture_ns


def test_duplicate_cache_keeps_old_times_and_l2_rejects_repeat():
    src, _ = source()
    reader = NativeLiveInputReader((src,))
    admission = InputAdmission(AdmissionConfig(100_000_000, 0))
    first = admission(acquire(reader.read(TickContext(0, 1_002_000_000))))
    second = admission(acquire(reader.read(TickContext(1, 1_022_000_000))))
    assert not second.accepted and second.rejected[0].reason.value == 'DUPLICATE'
    assert src._latest == first.accepted[0].mcu_wheel
    expired = read(src, 2, 1_100_000_001)
    assert not expired.samples and expired.health.state is DeviceHealthState.DEGRADED
    assert src.integrity_snapshot() is None


@pytest.mark.parametrize('changed', ({'boot_id':124}, {'session_id':457},
    {'config_revision':4}, {'config_crc32':38}, {'config_length':125},
    {'left_speed_um_s':1_500_001}))
def test_identity_config_and_overspeed_faults_stay_latched(changed):
    src, cache = source(feedback(**changed))
    with pytest.raises(ProtocolFault):
        read(src)
    cache[0] = feedback()
    with pytest.raises(ProtocolFault):
        read(src)


@pytest.mark.parametrize('bad', ('missing','metadata','unhealthy','uncertain','future'))
def test_loss_is_explicit_and_never_fresh_zero(bad):
    src, cache = source()
    if bad == 'missing': cache[0] = None
    elif bad == 'metadata': cache[0] = replace(cache[0], feedback=replace(cache[0].feedback, measurement_metadata=False))
    elif bad == 'unhealthy': cache[0] = replace(cache[0], feedback=replace(cache[0].feedback, flags=GRAY_MONITOR))
    elif bad == 'uncertain': cache[0] = replace(cache[0], earliest_capture_ns=996_000_000)
    else: cache[0] = replace(cache[0], receipt_ns=1_003_000_000)
    snapshot = read(src)
    assert snapshot.samples == () and snapshot.health.state is DeviceHealthState.DEGRADED


def test_stop_requested_counts_remain_ready_without_granting_arm():
    o = feedback(state=3, fault=1)
    o = replace(o, config_confirmed=False, post_commit_baseline=False)
    src, _ = source(o)
    snapshot = read(src)
    assert snapshot.health.state is DeviceHealthState.OK
    m = snapshot.samples[0].mcu_wheel
    assert m.state == 3 and m.fault == 1
    assert not m.config_confirmed and not m.post_commit_baseline


def test_closed_source_does_not_call_owner():
    src = PicoEncoderSource(encoder_config(), lambda now: pytest.fail('closed source called owner'))
    src.close()
    with pytest.raises(RuntimeError, match='closed'):
        read(src)


@pytest.mark.parametrize('change', ({'capture_us':999_999}, {'sequence':1}, {'arm_epoch':1}))
def test_capture_sequence_epoch_regression_is_not_hidden(change):
    src, cache = source()
    read(src)
    cache[0] = feedback(1, **change)
    with pytest.raises(ProtocolFault):
        read(src, 1)


@pytest.mark.parametrize('change', ({'captured_monotonic_ns':1_002_000_000}, {'sequence':99},
    {'kind':'ekf_heading'}, {'values':(DataField('left_mps', 9.),)}))
def test_typed_sample_rejects_retiming_relabeling_and_conflicting_values(change):
    src, _ = source()
    sample = read(src).samples[0]
    with pytest.raises(ContractValidationError):
        replace(sample, **change)


def test_l3_consumes_each_real_mcu_window_once_and_checkpoint_restores():
    cfg = resolved_config().runtime.composition.live_control.control.estimation
    estimator, restored = NativeStateEstimator(cfg), None
    src, cache = source()
    for tick in range(9):
        if tick:
            f = feedback(tick)
            if tick % 2:
                old = cache[0].feedback
                # Acquisition advances, count/time fit does not. Decayed speed
                # bounds must not become an independent zero/velocity update.
                f = replace(f, feedback=replace(f.feedback,
                    left_window_start_us=old.left_window_start_us, left_window_end_us=old.left_window_end_us,
                    right_window_start_us=old.right_window_start_us, right_window_end_us=old.right_window_end_us))
            cache[0] = f
        frame = admitted(src, tick)
        estimate = estimator(frame)
        velocity_updates = [e for e in estimator.last_update_evidence if e.update_type == 'VELOCITY']
        assert bool(velocity_updates) is (tick > 0 and tick % 2 == 0)
        if restored is not None:
            assert restored(frame) == estimate
        if tick == 4:
            restored = NativeStateEstimator(cfg)
            cp = _decode_production_value(encode_value(estimator.checkpoint()), NativeEstimatorStateCheckpoint, 'checkpoint')
            restored.restore(cp)
    anchor = estimator.checkpoint().local_filter.encoder_anchor
    assert anchor.mcu_capture_us == cache[0].feedback.capture_us
    assert anchor.mcu_identity == (123,456,3,37,1_000_000_000,1_000_000_000)
    assert estimate.local_pose.x_m > 0


def test_l3_physical_bound_uses_original_mcu_duration_instead_of_mapped_host_jitter():
    cfg = resolved_config().runtime.composition.live_control.control.estimation
    estimator = NativeStateEstimator(cfg)
    src, cache = source()
    estimator(admitted(src, 0))
    o = feedback(1, left_count=30, right_count=30)
    # Same20ms MCU interval,200us shift within the closed clock uncertainty.
    cache[0] = replace(o, earliest_capture_ns=o.earliest_capture_ns-200_000)
    result = estimator(admitted(src, 1))
    assert result.local_pose.x_m >= .029


def test_output_commit_time_is_independent_of_original_encoder_capture():
    o = feedback(left_output_ppm=120_000, right_output_ppm=-90_000,
        output_applied_us=1_000_005)
    src, _ = source(o)
    m = read(src).samples[0].mcu_wheel
    assert m.output_applied_us == m.capture_us+5
    assert (m.left_output_ppm, m.right_output_ppm) == (120_000,-90_000)


def test_real_c_endpoint_closes_config_baseline_and_measurement_metadata(native, config):
    from test_pico_drive_control import Pair
    p = Pair(native, config)
    p.configure()
    c = PicoEncoderConfig.from_session('ENCODER', p.session)
    src = PicoEncoderSource(c, p.session.latest)
    snapshot = src.read(TickContext(0,p.now))
    m = snapshot.samples[0].mcu_wheel
    assert m.config_revision == config.revision and m.config_crc32 == config.crc32
    assert m.config_confirmed and m.post_commit_baseline
    assert m.left_count == m.right_count == 0
    assert not m.left_velocity_valid and not m.right_velocity_valid
    # Baseline count authority is useful even though no velocity fit exists.
    values = {v.key:v.value for v in snapshot.samples[0].values}
    assert values['rejection_code'] == 'BASELINE' and values['trust'] == 0.
    p.exchange(p.session.stop_request(p.now))
    p.step()
    stopped = src.read(TickContext(1,p.now))
    assert stopped.health.state is DeviceHealthState.OK
    assert stopped.samples[0].mcu_wheel.fault == 1
    assert not stopped.samples[0].mcu_wheel.config_confirmed


# Native fixture compiles the real endpoint; it opens no device.
from test_pico_drive_config import native, config as drive_config


@pytest.fixture(name='config')
def real_drive_config(drive_config):
    return drive_config


def test_mapping_revision_regression_cannot_relabel_a_new_measurement():
    src, cache = source()
    read(src)
    cache[0] = replace(feedback(1), mapping_revision=0)
    with pytest.raises(ProtocolFault, match='REGRESSION'):
        read(src,1)


@pytest.mark.parametrize('change', ({'left_count':1 << 63}, {'capture_us':1 << 64},
    {'right_uncertainty_um_s':1 << 32}, {'config_crc32':1 << 32},
    {'left_window_start_us':1_000_000}, {'post_commit_baseline':1}))
def test_typed_mcu_measurement_rejects_wire_overflow_and_inconsistent_metadata(change):
    src, _ = source()
    m = read(src).samples[0].mcu_wheel
    with pytest.raises(ContractValidationError):
        replace(m, **change)


def test_receipt_after_tick_uses_only_original_known_sample_then_admits_the_new_measurement():
    src, cache = source()
    reader = NativeLiveInputReader((src,))
    admission = InputAdmission(AdmissionConfig(100_000_000, 0))
    first = admission(acquire(reader.read(TickContext(0, 1_002_000_000))))
    known = first.accepted[0]
    # The mailbox changes after the tick stamp but before the source reads it.
    cache[0] = replace(feedback(1), receipt_ns=1_022_000_001)
    early_raw = reader.read(TickContext(1, 1_022_000_000))
    assert early_raw.device_health[0].state is DeviceHealthState.OK
    sample = early_raw.samples[0]
    assert sample.sequence == known.source_sequence
    assert sample.captured_monotonic_ns == known.captured_monotonic_ns
    assert sample.mcu_wheel == known.mcu_wheel
    early = admission(acquire(early_raw))
    assert not early.accepted and early.rejected[0].reason.value == 'DUPLICATE'
    assert not early.degraded_sources
    assert src.integrity_snapshot().source_sequence == known.source_sequence
    later = admission(acquire(reader.read(TickContext(2, 1_022_000_002))))
    assert not later.rejected and len(later.accepted) == 1
    new = later.accepted[0]
    assert new.source_sequence == 2 and new.mcu_wheel.receipt_ns == 1_022_000_001
    assert new.mcu_wheel.capture_us == 1_020_000
    assert new.captured_monotonic_ns == cache[0].earliest_capture_ns


@pytest.mark.parametrize('previous', (False, True))
def test_future_receipt_without_fresh_known_sample_waits_instead_of_synthesizing_zero(previous):
    src, cache = source()
    if previous:
        read(src)
    now = 1_122_000_000 if previous else 1_002_000_000
    cache[0] = replace(feedback(6 if previous else 0), receipt_ns=now+1)
    pending = read(src, 1, now)
    assert pending.samples == () and pending.health.state is DeviceHealthState.DEGRADED
    assert pending.health.reason == 'PICO_FEEDBACK_PENDING'
    assert src.integrity_snapshot() is None
    ready = read(src, 2, now+2)
    assert len(ready.samples) == 1
    assert ready.samples[0].captured_monotonic_ns == cache[0].earliest_capture_ns
    assert ready.samples[0].mcu_wheel.capture_us == cache[0].feedback.capture_us


@pytest.mark.parametrize('bad', ('boot','config','overspeed','unhealthy','window','epoch','fault','config_revoked','baseline_revoked'))
def test_new_restrictive_or_invalid_future_feedback_cannot_hide_behind_known_sample(bad):
    src, cache = source()
    known = read(src).samples[0].mcu_wheel
    o = replace(feedback(1), receipt_ns=1_022_000_001)
    f = o.feedback
    if bad == 'boot': f = replace(f, boot_id=f.boot_id+1)
    elif bad == 'config': f = replace(f, config_crc32=f.config_crc32+1)
    elif bad == 'overspeed': f = replace(f, left_speed_um_s=1_500_001)
    elif bad == 'unhealthy': f = replace(f, flags=GRAY_MONITOR)
    elif bad == 'window': f = replace(f, left_window_start_us=f.capture_us+1)
    elif bad == 'epoch': f = replace(f, arm_epoch=f.arm_epoch+1)
    elif bad == 'fault': f = replace(f, state=3, fault=2)
    elif bad == 'config_revoked': o = replace(o, config_confirmed=False, post_commit_baseline=False)
    else: o = replace(o, post_commit_baseline=False)
    cache[0] = replace(o, feedback=f)
    if bad in {'boot','config','overspeed','window'}:
        with pytest.raises((ProtocolFault, ContractValidationError)):
            read(src, 1)
    else:
        result = read(src, 1)
        assert result.samples == () and result.health.state is DeviceHealthState.DEGRADED
    assert src._previous == known  # The invalid/new permission never rewrites history.


def test_future_active_feedback_preserves_known_armed_zero_authority_without_count_loss():
    src, cache = source(feedback(state=1))
    known = read(src).samples[0].mcu_wheel
    cache[0] = replace(feedback(1,state=2), receipt_ns=1_022_000_001)
    pending = read(src,1)
    assert pending.health.state is DeviceHealthState.OK
    assert pending.samples[0].mcu_wheel == known
    ready = read(src,2,1_022_000_002)
    assert ready.samples[0].mcu_wheel.state == 2


@pytest.mark.parametrize('bad', ('missing','unhealthy'))
def test_future_receipt_cannot_revive_cached_authority_after_an_explicit_outage(bad):
    src, cache = source()
    known = read(src).samples[0].mcu_wheel
    cache[0] = None if bad == 'missing' else feedback(1,flags=GRAY_MONITOR)
    outage = read(src,1)
    assert outage.health.state is DeviceHealthState.DEGRADED and not outage.samples
    cache[0] = replace(feedback(2),receipt_ns=1_042_000_001)
    pending = read(src,2)
    assert pending.health.state is DeviceHealthState.DEGRADED and not pending.samples
    assert src._previous == known and src.integrity_snapshot() is None
    ready = read(src,3,1_042_000_002)
    assert ready.health.state is DeviceHealthState.OK
    assert ready.samples[0].mcu_wheel.capture_us == 1_040_000


@pytest.mark.parametrize('bad', ('missing','unhealthy','metadata'))
def test_known_duplicate_cannot_restore_revoked_cache_until_genuine_new_acquisition(bad):
    src, cache = source()
    known_observation = cache[0]
    reader = NativeLiveInputReader((src,))
    admission = InputAdmission(AdmissionConfig(100_000_000, 0))
    first = admission(acquire(reader.read(TickContext(0,1_002_000_000))))
    known = first.accepted[0].mcu_wheel
    if bad == 'missing': cache[0] = None
    elif bad == 'unhealthy': cache[0] = feedback(1,flags=GRAY_MONITOR)
    else: cache[0] = feedback(1,measurement_metadata=False)
    outage = reader.read(TickContext(1,1_022_000_000))
    assert not outage.samples and outage.device_health[0].state is DeviceHealthState.DEGRADED
    assert not admission(acquire(outage)).accepted
    cache[0] = known_observation
    for tick in (2,3):
        repeated = reader.read(TickContext(tick,1_022_000_000+tick))
        assert not repeated.samples
        assert repeated.device_health[0].state is DeviceHealthState.DEGRADED
        assert repeated.device_health[0].reason == 'PICO_MEASUREMENT_NOT_NEW'
        rejected = admission(acquire(repeated))
        assert not rejected.accepted and rejected.degraded_sources == (src.device_id,)
        assert src.integrity_snapshot() is None
        assert src._previous == known and src._latest is None
    cache[0] = feedback(2)
    restored = admission(acquire(reader.read(TickContext(4,1_042_000_000))))
    assert not restored.rejected and not restored.degraded_sources
    assert restored.accepted[0].source_sequence == 3
    assert restored.accepted[0].mcu_wheel.capture_us == 1_040_000
    assert src.integrity_snapshot().source_sequence == 3
