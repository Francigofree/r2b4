"""X4 physical count, direction, integrity and recorded-unit regressions."""
from dataclasses import replace
import pytest
from rig import resolved_config
from v3.contracts import TickContext
from v3.adapters.gpio_counter import (
    GpioCounterChannelConfig, GpioCounterPairConfig, NativeGpioSignedCounterPair,
)
from v3.adapters.counter_encoder import NativeCounterEncoderBackend
from v3_test_fixtures import FakeGpio


@pytest.mark.parametrize('phase', range(4))
@pytest.mark.parametrize('direction', (1, -1))
@pytest.mark.parametrize('invert', (False, True))
def test_x4_counts_every_phase_in_both_directions_without_startup_motion(phase, direction, invert):
    # Complete Gray cycle. A rising with B=1 is positive before polarity.
    cycle = (0b00, 0b01, 0b11, 0b10)
    channel = GpioCounterChannelConfig(1, 2, invert=invert)
    config = GpioCounterPairConfig(channel, GpioCounterChannelConfig(3, 4))
    initial = cycle[phase]
    gpio = FakeGpio({1: initial >> 1, 2: initial & 1})
    pair = NativeGpioSignedCounterPair(gpio, config)
    try:
        assert pair.left_counter.snapshot().pulse_count == 0
        previous = initial
        for edge in range(1, 9):
            current = cycle[(phase + edge * direction) % 4]
            pin = 1 if (previous ^ current) & 2 else 2
            level = current >> 1 if pin == 1 else current & 1
            gpio.emit(pin, level, edge * 100_000, chip=0)
            snapshot = pair.left_counter.snapshot()
            assert snapshot.pulse_count == edge * direction * (-1 if invert else 1)
            assert snapshot.edge_history[-1].timestamp_ns == edge * 100_000
            previous = current
        assert snapshot.invalid_alerts == 0
    finally:
        pair.close()


def test_x4_bounce_and_immediate_reversal_preserve_signed_displacement():
    config = GpioCounterPairConfig(GpioCounterChannelConfig(1, 2), GpioCounterChannelConfig(3, 4))
    gpio = FakeGpio()
    pair = NativeGpioSignedCounterPair(gpio, config)
    try:
        for pin, level, stamp in ((2, 1, 100), (2, 0, 200), (2, 1, 300),
                                  (1, 1, 400), (2, 0, 500), (1, 0, 600)):
            gpio.emit(pin, level, stamp, chip=0)
        snapshot = pair.left_counter.snapshot()
        assert snapshot.pulse_count == 4
        assert [edge.pulse_count for edge in snapshot.edge_history] == [1, 0, 1, 2, 3, 4]
        assert snapshot.direction_changes_confirmed == 2
        assert snapshot.invalid_alerts == 0
    finally:
        pair.close()


@pytest.mark.parametrize('fault', ('duplicate', 'time_backwards', 'same_time', 'pin', 'level'))
def test_x4_corrupt_notification_never_becomes_trusted_displacement(fault):
    config = GpioCounterPairConfig(GpioCounterChannelConfig(1, 2), GpioCounterChannelConfig(3, 4))
    gpio = FakeGpio()
    pair = NativeGpioSignedCounterPair(gpio, config)
    try:
        gpio.emit(2, 1, 100, chip=0)
        if fault == 'duplicate': gpio.emit(2, 1, 200, chip=0)
        elif fault == 'time_backwards': gpio.emit(1, 1, 99, chip=0)
        elif fault == 'same_time': gpio.emit(1, 1, 100, chip=0)
        elif fault == 'pin': gpio.callbacks[1].function(0, 99, 1, 200)
        else: gpio.emit(1, True, 200, chip=0)
        snapshot = pair.left_counter.snapshot()
        assert snapshot.pulse_count == 1
        assert snapshot.invalid_alerts == 1
        assert pair.failed and not pair.running
        gpio.emit(1, 1, 300, chip=0)
        assert pair.left_counter.snapshot() == snapshot  # latched integrity failure
        assert len(snapshot.edge_history) == 1
    finally:
        pair.close()


@pytest.mark.parametrize('pin_name', ('pin_a', 'pin_b'))
def test_x4_notification_watchdog_covers_both_phases(pin_name):
    config = resolved_config().runtime.sensor_inputs.inputs.encoder_counter
    gpio = FakeGpio()
    pair = NativeGpioSignedCounterPair(gpio, config)
    try:
        gpio.levels[getattr(config.left, pin_name)] = 1
        pair.check_notification_delivery(1_000_000_000)
        with pytest.raises(OSError, match='ENCODER_NOTIFICATION_DELIVERY_STALLED:left'):
            pair.check_notification_delivery(1_040_000_000)
        assert pair.left_counter.snapshot().pulse_count == 0
    finally:
        pair.close()


def test_x4_one_revolution_preserves_calibrated_physical_distance():
    inputs = resolved_config().runtime.sensor_inputs.inputs
    assert inputs.encoder_backend.left_step_distance_m == pytest.approx(.000644429262323014 / 4)
    # 663 old A-rising periods become 2652 phase transitions, with unchanged
    # circumference. Test actual GPIO -> counter -> velocity-source geometry.
    config = replace(inputs.encoder_counter,
        left=replace(inputs.encoder_counter.left, invert=False),
        right=replace(inputs.encoder_counter.right, invert=False))
    gpio = FakeGpio()
    pair = NativeGpioSignedCounterPair(gpio, config)
    backend = NativeCounterEncoderBackend(pair.left_counter, pair.right_counter,
        inputs.encoder_backend, snapshot_pair=pair.snapshot_pair)
    try:
        backend.read(TickContext(0, 1_000_000_000))
        stamp = 1_000_000_000
        for _ in range(663):
            for name, level in (('pin_b', 1), ('pin_a', 1), ('pin_b', 0), ('pin_a', 0)):
                stamp += 200_000
                for channel in (config.left, config.right):
                    gpio.emit(getattr(channel, name), level, stamp, chip=config.gpio_chip)
        reading = backend.read(TickContext(1, stamp))
        assert reading.diagnostics.raw_left_pulse_count == 2652
        assert reading.diagnostics.raw_left_distance_m == pytest.approx(663 * .000644429262323014)
        assert reading.diagnostics.raw_right_distance_m == pytest.approx(reading.diagnostics.raw_left_distance_m)
    finally:
        pair.close()


def test_replay_retired_acquisition_policy_keeps_captured_metres_per_count():
    from v3.replay import _migrate_legacy_resolved_config_snapshot
    captured = {'__type__': 'NativeEncoderRuntimeConfig',
        'left_step_distance_m': .000644429262323014,
        'counter_gpio': {'__type__': 'GpioCounterChannelConfig',
            'pin_a': 23, 'pin_b': 24, 'a_debounce_micros': 150,
            'direction_guard_micros': 50, 'direction_change_confirm_edges': 3,
            'direction_change_confirm_window_micros': 250000}}
    migrated = _migrate_legacy_resolved_config_snapshot(captured)
    assert migrated['left_step_distance_m'] == captured['left_step_distance_m']
    assert migrated['counter_gpio'] == {'__type__': 'GpioCounterChannelConfig', 'pin_a': 23, 'pin_b': 24}
    assert 'a_debounce_micros' in captured['counter_gpio']  # immutable source


def test_pico_native_drive_contract_and_generated_x4_config(tmp_path):
    import shutil
    import subprocess
    from pathlib import Path
    from tools.pico_drive_config import generate
    compiler = shutil.which('cc')
    if compiler is None:
        pytest.skip('native C compiler required for the optional firmware pack')
    root = Path(__file__).resolve().parents[3]
    core = root / 'firmware' / 'pico_drive'
    binary = tmp_path / 'drive_core_test'
    subprocess.run([compiler, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wconversion',
        '-Wshadow', '-UNDEBUG', '-I', str(core / 'include'),
        str(core / 'src' / 'drive_core.c'), str(core / 'tests' / 'drive_core_test.c'),
        '-lm', '-o', str(binary)], check=True, capture_output=True, text=True)
    result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
    assert 'closed-loop: PASS' in result.stdout
    header = generate(root, tmp_path / 'generated').read_text()
    resolved = resolved_config(root).runtime.sensor_inputs.inputs.encoder_backend
    assert f'{resolved.left_step_distance_m:.17g}' in header
    assert 'Measurement image: motor output disabled' in header


def test_invalid_startup_callback_cannot_be_overwritten_by_running_state():
    config = GpioCounterPairConfig(GpioCounterChannelConfig(1, 2), GpioCounterChannelConfig(3, 4))

    class CorruptStartup(FakeGpio):
        def callback(self, handle, pin, edge, function):
            result = super().callback(handle, pin, edge, function)
            function(0, pin, True, 100)  # malformed before __init__ returns
            return result

    with pytest.raises(OSError, match='ENCODER_X4_INITIALIZATION_INVALID'):
        NativeGpioSignedCounterPair(CorruptStartup(), config)
