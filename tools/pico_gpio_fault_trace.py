"""Read frozen Pico GPIO fault evidence after STOP; no actuation or fault clearing.

The optional firmware sampler owns raw bytes. This maintenance process writes
them directly to disk, outside the resident control interpreter.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import struct
import time

from tools.pico_drive_update import EvidenceTransport, MaintenanceSession, _wait, stopped_evidence
from v3.adapters.pico_drive import Kind, ProtocolFault
from v3.adapters.pico_drive_control import PicoControlOwner, acquisition_fault_description
from v3.adapters.pico_drive_process import open_pico_transport
from r2b4_orchestration.config import ConfigResolver
from v3.host_cli import hardware_guard
from v3.pico_config import encoder_identity

HEADER = struct.Struct('<QQIIQIIII')


class TraceSession(MaintenanceSession):
    trace_result = None

    def trace_request(self, offset, count, now_ns):
        if self.state != 3 or self.device_fault != 3:
            raise ProtocolFault('GPIO trace requires latched acquisition fault')
        if type(offset) is not int or type(count) is not int or not 0 <= offset < 32768 or not 1 <= count <= 128:
            raise ValueError('invalid bounded trace request')
        self.trace_result = None
        return self._command(Kind.TRACE, self._identity()+struct.pack('<II', offset, count), now_ns)

    def ingest(self, frame, receipt_ns):
        if frame.kind != Kind.TRACE:
            return super().ingest(frame, receipt_ns)
        self._now(receipt_ns)
        pending = self.pending
        if pending is None or pending.frame.kind != Kind.TRACE or frame.sequence != pending.frame.sequence:
            raise ProtocolFault('unsolicited GPIO trace')
        if len(frame.payload) < HEADER.size:
            raise ProtocolFault('short GPIO trace')
        boot, session, detail, hz, frozen, offset, total, index, flags = HEADER.unpack_from(frame.payload)
        requested_offset, count = struct.unpack_from('<II', pending.frame.payload, 16)
        if (boot != self.hello.boot_id or session != self.session_id or not 0 < detail < 512
                or hz != 20_000_000 or not frozen or total != 32768 or not 0 <= index < total
                or flags & ~15 or offset != requested_offset or offset+count > total
                or len(frame.payload) != HEADER.size+count):
            raise ProtocolFault('invalid GPIO trace identity/metadata/range')
        metadata = dict(boot_id=boot, session_id=session, acquisition_fault_detail=detail,
                        sample_hz=hz, frozen_us=frozen, total_bytes=total, write_index=index, flags=flags)
        self.trace_result = metadata, frame.payload[HEADER.size:]
        self.pending = None


def analyze(data, metadata):
    """Digital input samples only; no analog voltage or exact IRQ-time claim."""
    index = metadata['write_index']
    samples = data[index:]+data[:index]
    period_ns = 1_000_000_000/metadata['sample_hz']
    report = dict(qualified_sampling=bool(metadata['flags'] & 1) and not metadata['flags'] & 14,
        window_ns=len(samples)*period_ns, pin_base=0, pin_count=8,
        time_scope='relative sample time; frozen_us is the later MCU freeze observation', wheels={})
    for side, shift in (('left', 0), ('right', 2)):
        previous, start = None, 0
        changes, illegal, minimum, examples = 0, 0, None, []
        for i, value in enumerate(samples):
            phase = (value >> shift) & 3
            if previous is not None and phase != previous:
                duration = (i-start)*period_ns
                minimum = duration if minimum is None else min(minimum, duration)
                changes += 1
                if phase ^ previous == 3:
                    illegal += 1
                    if len(examples) < 16:
                        examples.append(dict(sample=i, from_phase=previous, to_phase=phase,
                                             gpio_byte=value, previous_gpio_byte=samples[i-1]))
                start = i
            previous = phase
        report['wheels'][side] = dict(changes=changes, illegal_two_bit_jumps=illegal,
                                     minimum_observed_state_ns=minimum, first_illegal=examples)
    return report


def collect(root, output):
    output.mkdir(parents=True, exist_ok=False)
    resolved = ConfigResolver.for_project(root).resolve()
    provider = resolved.runtime.composition.motor_output
    session = TraceSession(bytes.fromhex(provider.board_id_hex), encoder_identity(resolved.runtime.sensor_inputs.inputs))
    report = dict(status='FAIL', motor_commands_allowed=False, errors=[])
    owner = None
    try:
        with hardware_guard(root), (output/'wire.bin').open('xb') as wire:
            transport = EvidenceTransport(open_pico_transport(provider), wire, configure=False)
            transport.allowed.add(Kind.TRACE)
            owner = PicoControlOwner(transport, session)
            _wait(lambda: (owner.poll(), session.hello is not None and session.feedback is not None)[1],
                  provider.ready_timeout_s, 'HELLO/feedback unavailable', interval_s=.0001)
            if session.state != 3 or session.device_fault != 3:
                raise ProtocolFault('no latched acquisition fault to inspect')
            owner.request_stop()
            ack_ns = None
            def stopped():
                nonlocal ack_ns
                owner.poll()
                if session.last_ack and session.last_ack.request_kind == Kind.STOP and not session.pending:
                    ack_ns = ack_ns or time.monotonic_ns()
                    return stopped_evidence(session, ack_ns, time.monotonic_ns())
            report['stopped'] = _wait(stopped, provider.stop_timeout_s, 'fresh STOP/output evidence unavailable', interval_s=.0001)
            data, metadata = bytearray(), None
            for offset in range(0, 32768, 128):
                _wait(lambda: (owner.poll(), not session.pending and not session.pending_sync)[1],
                      .5, 'normal request did not settle', interval_s=.0001)
                session.trace_request(offset, 128, time.monotonic_ns())
                result = _wait(lambda: (owner.poll(), session.trace_result)[1],
                               .5, 'GPIO trace response unavailable', interval_s=.0001)
                if metadata is not None and result[0] != metadata:
                    raise ProtocolFault('GPIO trace changed during read')
                metadata = result[0]
                data.extend(result[1])
            raw = bytes(data)
            (output/'gpio.bin').write_bytes(raw)
            report.update(status='PASS', metadata=metadata, raw_sha256=hashlib.sha256(raw).hexdigest(),
                fault=acquisition_fault_description(metadata['acquisition_fault_detail']),
                analysis=analyze(raw, metadata), tx_kind_counts=transport.counts)
    except (Exception, KeyboardInterrupt) as exc:
        report['errors'].append(f'{type(exc).__name__}:{exc}')
    finally:
        if owner is not None:
            owner.close()
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    report = collect(Path(__file__).resolve().parents[1], args.output_dir.resolve())
    print(json.dumps({key:report[key] for key in ('status', 'errors')}))
    return int(report['status'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())
