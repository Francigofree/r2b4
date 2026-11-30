"""Execute actual pioasm words in a small model of the opcodes used here.

This proves sampled-state dispatch/cycle alignment, not pad synchronizers,
voltage, metastability, minimum physical pulse width or silicon timing.
"""
import os
from pathlib import Path
import re
import shutil
import subprocess

import pytest

MASK = (1 << 32)-1
PHASE = {0: 0, 2: 1, 3: 2, 1: 3}  # Raw Y position for pin bits (B,A).


@pytest.fixture(scope='module')
def programs(tmp_path_factory):
    assembler = os.environ.get('R2B4_PIOASM') or shutil.which('pioasm')
    if not assembler:
        pytest.skip('PIO assembly model requires SDK pioasm (R2B4_PIOASM)')
    root = Path(__file__).resolve().parents[3]/'firmware/pico_drive'
    output = tmp_path_factory.mktemp('pio_assembled')
    results = []
    for index, source in enumerate((root/'vendor/quadrature_encoder_substep.pio',
                                    root/'src/encoder_gray_monitor.pio')):
        header = output/f'{index}.h'
        subprocess.run([assembler, '-o', 'c-sdk', str(source), str(header)], check=True, capture_output=True)
        text = header.read_text()
        body = text.split('program_instructions[] = {')[1].split('};')[0]
        words = [int(word, 16) for word in re.findall(r'^\s*(0x[0-9a-f]+)', body, re.M)]
        wrap_target = int(re.search(r'_wrap_target (\d+)', text)[1])
        wrap = int(re.search(r'_wrap (\d+)', text)[1])
        assert len(words) == 32
        results.append((words, wrap_target, wrap))
    return results


class Machine:
    def __init__(self, program, phase, *, counter):
        self.words, self.wrap_target, self.wrap = program
        self.counter = counter
        self.pc = 9 if counter else 8
        self.x, self.y, self.osr, self.isr = 0, PHASE[phase], (~phase)&31, 0
        self.shifted = self.delay = 0
        self.fifo, self.samples = [], []
        self.irq_at = None

    def tick(self, pins, time):
        if self.irq_at is not None:
            return
        if self.delay:
            self.delay -= 1
            return
        instruction = self.words[self.pc]
        opcode, arg = instruction >> 13, instruction & 255
        next_pc = self.wrap_target if self.pc == self.wrap else self.pc+1
        self.delay = (instruction >> 8)&31
        count = (arg&31) or 32
        def source(which):
            return {0: pins, 1: self.x, 2: self.y, 3: 0,
                    5: MASK if not self.fifo else 0, 6: self.isr, 7: self.osr}[which]
        if opcode == 0:  # JMP: all conditions used by these programs.
            condition, target = arg >> 5, arg&31
            if condition == 0:
                next_pc = target
            elif condition in (2, 4):
                value = self.x if condition == 2 else self.y
                if value:
                    next_pc = target
                if condition == 2: self.x = (value-1)&MASK
                else: self.y = (value-1)&MASK
            else:
                raise AssertionError(f'unsupported JMP {condition}')
        elif opcode == 2:  # IN, shift left; counter autopush only.
            value = source(arg >> 5)
            if arg >> 5 == 0:
                self.samples.append((time, pins))
            self.isr = ((self.isr << count) | (value & ((1 << count)-1)))&MASK
            self.shifted = min(32, self.shifted+count)
            if self.counter and self.shifted >= 32:
                assert len(self.fifo) < 4, 'unexpected counter FIFO stall'
                self.fifo.append(self.isr)
                self.isr = self.shifted = 0
        elif opcode == 3:  # OUT ISR, bits; no autopull.
            assert arg >> 5 == 6
            self.isr, self.shifted = self.osr & ((1 << count)-1), count
            self.osr >>= count
        elif opcode == 5:  # MOV (NOP is MOV Y,Y).
            destination, operation = arg >> 5, (arg >> 3)&3
            value = source(arg&7)
            if operation == 1: value = (~value)&MASK
            elif operation == 2: value = int(f'{value:032b}'[::-1], 2)
            else: assert operation == 0
            if destination == 1: self.x = value
            elif destination == 2: self.y = value
            elif destination == 5: next_pc = value&31
            elif destination == 7: self.osr = value
            else: raise AssertionError(f'unsupported MOV {destination}')
        elif opcode == 6:  # IRQ WAIT: remains halted, flag never cleared.
            assert arg == 0x30
            self.irq_at = time
        elif opcode == 7:
            assert arg >> 5 == 1
            self.x = arg&31
        else:
            raise AssertionError(f'unsupported opcode {opcode}')
        self.pc = next_pc


@pytest.mark.parametrize('old', range(4))
@pytest.mark.parametrize('new', range(4))
@pytest.mark.parametrize('drain_period', (None, 3, 29))
def test_all_sampled_transitions_alignment_irq_and_fifo_full(programs, old, new, drain_period):
    counter = Machine(programs[0], old, counter=True)
    monitor = Machine(programs[1], old, counter=False)
    for time in range(200):
        pins = old if time < 50 else new
        counter.tick(pins, time); monitor.tick(pins, time)
        if drain_period and time % drain_period == 0 and len(counter.fifo) >= 2:
            del counter.fifo[:2]  # Complete pairs, as in the physical reader.
    illegal = old ^ new == 3
    if illegal:
        assert monitor.irq_at is not None
        observed = next(t for t, phase in monitor.samples if phase == new)
        assert monitor.irq_at-observed == 4
        # Explicitly exercise the upstream counter's known alias.
        if (old, new) == (3, 0):
            assert counter.irq_at is None
        else:
            assert counter.irq_at is not None
    else:
        assert counter.irq_at is monitor.irq_at is None
        assert counter.samples == monitor.samples
        assert counter.samples[0][0] == 5
        assert all(b[0]-a[0] == 13 for a, b in zip(counter.samples, counter.samples[1:]))
        delta = (counter.y-PHASE[old])&MASK
        expected = 0 if old == new else 1 if (PHASE[new]-PHASE[old]) % 4 == 1 else MASK
        assert delta == expected


def test_repeated_forward_reverse_and_bounce_keep_monitor_in_phase(programs):
    counter = Machine(programs[0], 0, counter=True)
    monitor = Machine(programs[1], 0, counter=False)
    phases = [0, 2, 0, 2, 3, 1, 0, 1, 3, 2, 0]*3
    for time in range(40*len(phases)):
        pins = phases[min(time//40, len(phases)-1)]
        counter.tick(pins, time); monitor.tick(pins, time)
        if time % 47 == 0 and len(counter.fifo) >= 2:
            del counter.fifo[:2]
    assert counter.irq_at is monitor.irq_at is None
    assert counter.samples == monitor.samples and counter.y == 0
