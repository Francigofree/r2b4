"""Maintenance cannot infer a safe reset from a STOP ACK or picotool exit code."""
from contextlib import nullcontext
from dataclasses import replace
from types import SimpleNamespace

import pytest

from tools import pico_drive_update as update
from v3.adapters.pico_drive import ClockInterval, ProtocolFault
from v3.adapters.pico_drive_control import ControlFeedback
from v3.config import ConfigResolver


def session():
    clock = ClockInterval()
    clock.observe(1_000_000_000, 1_000_100, 1_000_200, 1_000_300_000)
    f = ControlFeedback(sequence=1, boot_id=1, session_id=2, capture_us=1_020_000,
        left_count=0, right_count=0, left_edge_us=0, right_edge_us=0,
        left_speed_um_s=0, right_speed_um_s=0, flags=8,
        arm_epoch=3, applied_sequence=0, state=3, fault=3, output_applied_us=1_020_000,
        config_revision=0, config_crc32=0, config_length=0)
    return SimpleNamespace(feedback=f, receipt_ns=1_021_000_000, clock=clock)


def test_stopped_commit_uses_output_time_even_when_acquisition_is_faulted():
    s = session()
    result = update.stopped_evidence(s, 1_010_000_000, 1_022_000_000)
    assert result and result['output_commit_bounds_ns'][0] > 1_010_000_000
    s.feedback = replace(s.feedback, capture_us=0)
    assert update.stopped_evidence(s, 1_010_000_000, 1_022_000_000)


@pytest.mark.parametrize('changes', [
    {'state': 1}, {'state': 2}, {'flags': 24}, {'left_output_ppm': 1},
    {'right_output_ppm': -1}, {'output_applied_us': 0},
    {'output_applied_us': 1_005_000}, {'output_applied_us': 1_030_000},
])
def test_stop_ack_without_fresh_disabled_commit_is_insufficient(changes):
    s = session()
    s.feedback = replace(s.feedback, **changes)
    assert update.stopped_evidence(s, 1_010_000_000, 1_022_000_000) is None


def test_stale_commit_and_receipt_before_ack_are_rejected():
    s = session()
    assert update.stopped_evidence(s, 1_010_000_000, 1_200_000_000) is None
    assert update.stopped_evidence(s, s.receipt_ns, 1_022_000_000) is None


@pytest.mark.parametrize('session_type', [update.MaintenanceSession, update.ConfigurationSession])
@pytest.mark.parametrize('method', ['arm_request', 'goal_request', 'clear_request',
                                    'confirm_request', 'final_request'])
def test_updater_cannot_construct_actuation_or_fault_recovery(session_type, method):
    s = session_type(b'12345678', bytes(32))
    with pytest.raises(ProtocolFault, match='forbidden'):
        getattr(s, method)()


def test_rejected_reset_never_loads_even_if_picotool_returns_success(tmp_path, monkeypatch):
    provider = ConfigResolver.for_project(update.ROOT).resolve().runtime.composition.motor_output
    calls = []
    def run(args, **kwargs):
        calls.append(args[1])
        return SimpleNamespace(returncode=0, stdout='r2b4_pico_drive pico2_w RP2350')
    monkeypatch.setattr(update.subprocess, 'run', run)
    monkeypatch.setattr(update, 'hardware_guard', lambda _: nullcontext())
    monkeypatch.setattr(update, 'bootsel_present', lambda _: False)
    monkeypatch.setattr(update, 'application_check', lambda *args, **kwargs: {'hello': {'boot_id': 123}})
    def rejected(predicate, timeout_s, description):
        assert not predicate()
        raise TimeoutError(description)
    monkeypatch.setattr(update, '_wait', rejected)
    firmware = tmp_path/'firmware.uf2'
    firmware.write_bytes(b'validated by mocked picotool')
    report = update.update(firmware, tmp_path/'picotool', tmp_path/'result')
    assert report['board_id'] == provider.board_id_hex
    assert report['status'] == 'FAIL'
    assert calls == ['info', 'reboot']
    assert 'rejected BOOTSEL' in report['errors'][0]


@pytest.mark.parametrize('new_boot', [123, 456])
def test_automatic_cycle_holds_exclusive_guard_and_requires_new_boot(tmp_path, monkeypatch, new_boot):
    events = []
    class Guard:
        def __enter__(self): events.append('lock')
        def __exit__(self, *args): events.append('unlock')
    monkeypatch.setattr(update, 'hardware_guard', lambda _: Guard())
    monkeypatch.setattr(update, 'bootsel_present', lambda *args, **kwargs: False)
    monkeypatch.setattr(update, '_wait', lambda *args, **kwargs: True)
    def run(args, **kwargs):
        if args[1] != 'info':
            assert 'lock' in events and 'unlock' not in events
        events.append(args[1])
        return SimpleNamespace(returncode=0, stdout='r2b4_pico_drive pico2_w RP2350')
    monkeypatch.setattr(update.subprocess, 'run', run)
    def check(*args, configure, **kwargs):
        events.append('new-config-stop' if configure else 'old-stop-proof')
        return {'hello': {'boot_id': new_boot if configure else 123}}
    monkeypatch.setattr(update, 'application_check', check)
    firmware = tmp_path/'firmware.uf2'
    firmware.write_bytes(b'UF2 snapshot')
    report = update.update(firmware, tmp_path/'picotool', tmp_path/'result')
    # info is an offline operation before hardware ownership.
    assert events == ['info', 'lock', 'old-stop-proof', 'reboot', 'load',
                      'reboot', 'new-config-stop', 'unlock']
    assert report['status'] == ('PASS' if new_boot != 123 else 'FAIL')
    assert (tmp_path/'result'/'firmware.uf2').read_bytes() == b'UF2 snapshot'
