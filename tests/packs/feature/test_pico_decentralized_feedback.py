"""Independent acquisition, permission and finite command lifetime regressions."""
from dataclasses import replace
import json
from types import SimpleNamespace

import pytest

from rig import resolved_config
from test_pico_encoder_boundary import source, read
from test_pico_drive_control import pair, native, config
from v3.adapters.pico_drive import Kind, ProtocolFault
from v3.adapters.resident_command import ResidentCommandClient, ResidentCommandMailboxConfig
from v3.capture_encoding import encode_value
from v3.contracts import DeviceHealth, DeviceHealthState, MotionValidity, TickContext, WheelVelocitySetpoint
from v3.layers.l1_acquisition import acquire
from v3.layers.l2_admission import AdmissionConfig, AdmissionStateCheckpoint, InputAdmission
from v3.layers.l11_servo_control import WheelServoConfig, WheelServoController
from v3.adapters.live_inputs import NativeLiveInputReader
from v3.operator_controller import OperatorController
from v3.replay import _decode_production_value


@pytest.mark.parametrize('condition', ('fresh', 'stale', 'failed', 'missing', 'changed', 'regressed'))
def test_cached_acquisition_never_renews_or_bypasses_admission(condition):
    src, cache = source()
    reader = NativeLiveInputReader((src,))
    admission = InputAdmission(AdmissionConfig(100_000_000, 0))
    first = admission(acquire(reader.read(TickContext(0, 1_002_000_000))))
    restored = InputAdmission(AdmissionConfig(100_000_000, 0))
    restored.restore(_decode_production_value(encode_value(admission.checkpoint()), AdmissionStateCheckpoint, 'L2'))
    snapshot = acquire(reader.read(TickContext(1, 1_022_000_000)))
    if condition == 'stale':
        snapshot = replace(snapshot, context=TickContext(2, 1_102_000_000))
    elif condition == 'failed':
        snapshot = replace(snapshot, io_health=(DeviceHealth(src.device_id, DeviceHealthState.FAILED, 'INJECTED'),))
    elif condition == 'missing':
        snapshot = replace(snapshot, samples=())
    elif condition == 'changed':
        s = snapshot.samples[0]
        snapshot = replace(snapshot, samples=(replace(s, mcu_wheel=replace(s.mcu_wheel, left_output_ppm=1)),))
    elif condition == 'regressed':
        # A lower sequence is a new invalid observation, never latest state.
        s = snapshot.samples[0]
        newer = replace(s, sequence=s.sequence+1,
                        mcu_wheel=replace(s.mcu_wheel, acquisition_sequence=s.sequence+1))
        admission(replace(snapshot, samples=(newer,)))
        restored.restore(admission.checkpoint())
    frame = admission(snapshot)
    assert restored(snapshot) == frame
    ctx = snapshot.context
    limits = resolved_config().runtime.composition.live_control.control.operational_constraints.wheel_limits
    servo = WheelServoController(WheelServoConfig(limits, 100_000_000, require_mcu_feedback=True))
    validity = MotionValidity(ctx, ctx.monotonic_ns+100_000_000, 'R2B4_ODOM_LOCAL', 'VELOCITY')
    request = servo(WheelVelocitySetpoint(ctx, .08, .08, motion_validity=validity), frame)
    assert not frame.accepted
    if condition == 'fresh':
        assert frame.mcu_feedback == first.mcu_feedback
        assert not request.motion_revoked and not request.wheel_servo.arm_zero
        assert request.wheel_servo.left_mps == request.wheel_servo.right_mps == .08
        assert frame.mcu_feedback[0].captured_monotonic_ns == first.accepted[0].captured_monotonic_ns
    else:
        assert not frame.mcu_feedback and request.motion_revoked


def test_stop_clear_ack_and_lease_revoke_permission_without_erasing_acquisition(pair):
    p, s = pair, pair.session
    p.configure()
    original = s.latest_measurement(p.now)
    p.exchange(s.stop_request(p.now))
    assert s.latest(p.now) is None
    assert s.latest_measurement(p.now) is original
    p.step()
    stopped = s.latest_measurement(p.now)
    p.exchange(s.clear_request(p.now))
    assert s.latest(p.now) is None
    assert s.latest_measurement(p.now) is stopped
    p.exchange(s.confirm_request(p.config, p.now))
    p.step()
    p.exchange(p.timed())
    p.step()
    armed = s.latest_measurement(p.now)
    assert s.latest(s._lease_expires_ns) is None
    assert s.latest_measurement(s._lease_expires_ns) is armed
    assert s.latest_measurement(armed.earliest_capture_ns+100_000_001) is None


def test_firmware_stop_clear_preserve_original_acquisition_without_new_servo_step(pair):
    p,s=pair,pair.session
    p.configure()
    capture=s.feedback.capture_us
    counts=(s.feedback.left_count,s.feedback.right_count)
    p.exchange(s.stop_request(p.now))
    p.feedback()  # No acquisition/servo step occurred after STOP.
    assert s.latest_measurement(p.now).feedback.capture_us==capture
    assert (s.feedback.left_count,s.feedback.right_count)==counts
    p.exchange(s.clear_request(p.now))
    p.feedback()  # CLEAR also cannot manufacture or erase a measurement.
    assert s.latest_measurement(p.now).feedback.capture_us==capture
    assert (s.feedback.left_count,s.feedback.right_count)==counts
    assert not s.latest(p.now).post_commit_baseline


def test_heartbeat_expiry_cannot_outlive_absolute_session_even_if_stop_producer_dies(tmp_path):
    now = [1_000_000_000]
    path = tmp_path/'command.json'
    client = ResidentCommandClient(ResidentCommandMailboxConfig(path), monotonic_ns=lambda: now[0])
    expiry = now[0]+300_000_000
    client.set_active_deadline(expiry)
    for advance in (0, 100_000_000, 190_000_000):
        now[0] += advance
        client.publish_teleop('finite', v_mps=.08, omega_rad_s=0., max_v_mps=.08,
                             max_omega_rad_s=.6, ttl_ns=200_000_000)
        assert json.loads(path.read_text())['expires_monotonic_ns'] <= expiry
    now[0] = expiry
    from v3.adapters.resident_command import CommandPublicationRejected
    with pytest.raises(CommandPublicationRejected, match='WATCHDOG_TIMEOUT'):
        client.publish_teleop('finite', v_mps=.08, omega_rad_s=0., max_v_mps=.08,
                             max_omega_rad_s=.6, ttl_ns=200_000_000)
    client.publish_stop('stop', ttl_ns=200_000_000)
    assert json.loads(path.read_text())['mode'] == 'STOP'


def test_cli_ack_requires_real_current_pico_application():
    src, cache = source()
    cache[0] = replace(cache[0], feedback=replace(cache[0].feedback,
        state=2, applied_sequence=7, output_applied_us=1_000_050,
        left_output_ppm=100_000, right_output_ppm=100_000))
    m = read(src).samples[0].mcu_wheel
    status = dict(state='RUNNING', safety_decision='ALLOW', enabled=True,
        monotonic_ns=1_002_000_000, left_output=None, right_output=None,
        wheel_servo={'left_mps':.08, 'right_mps':.08, 'mcu_permit':{
            k:getattr(m,k) for k in ('boot_id','session_id','arm_epoch','config_revision','config_crc32')}},
        mcu_feedback=encode_value(m))
    assert OperatorController._status_has_real_allow(status)
    for patch in ({'state':1}, {'applied_sequence':0}, {'config_confirmed':False},
                  {'arm_epoch':m.arm_epoch+1}, {'earliest_capture_ns':1},
                  {'output_applied_us':m.capture_us+100_000},
                  {'left_output_ppm':0,'right_output_ppm':0}):
        assert not OperatorController._status_has_real_allow({**status,
            'mcu_feedback':{**status['mcu_feedback'], **patch}})
    assert not OperatorController._status_has_real_allow({**status,
        'wheel_servo':{**status['wheel_servo'], 'arm_zero':True}})


def test_finite_cli_ack_wait_consumes_requested_interval(monkeypatch):
    from v3 import interface_cli
    now = [100.]
    stopped = []
    parameters = []
    class Interface:
        def read(self, resource):
            return dict(runtime_running=True, capture_mode='full', capture_hz=50)
        def execute(self, action, **kwargs):
            parameters.append(kwargs)
            now[0] += 1.5  # Includes command publication and delayed physical ACK.
            return dict(lifecycle='ACTIVE')
        def stop(self):
            stopped.append(now[0])
    monkeypatch.setattr(interface_cli, 'time', SimpleNamespace(
        monotonic=lambda:now[0], sleep=lambda dt:now.__setitem__(0, now[0]+dt)))
    result = interface_cli._run_timed_motion(Interface(),
        SimpleNamespace(command='forward', seconds=3., speed=.08),
        capture_mode='full', capture_hz=50, no_trigger=False)
    assert result['status'] == 'FINISHED'
    assert stopped == [103.]
    assert parameters[0]['session_watchdog_s'] == 3.
