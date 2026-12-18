"""Drive-disabled Pico firmware update; never constructs ARM, GOAL or CLEAR.

Uses the SDK/picotool reset interface, gated again by the MCU at reset time.
An already enumerated BOOTSEL device supports first installation/recovery.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import time

from v3.adapters.pico_drive import (
    HEALTHY, MOTOR_ENABLED, Hello, Kind, MappingUnavailable, ProtocolFault, WireParser,
)
from v3.adapters.pico_drive_config import drive_config
from v3.adapters.pico_drive_control import PicoControlOwner
from v3.adapters.pico_drive_process import PicoMotorSession, open_pico_transport
from r2b4_orchestration.config import ConfigResolver
from v3.host_cli import hardware_guard
from v3.pico_config import PicoDriveConfig, encoder_identity

ROOT = Path(__file__).resolve().parents[1]
_HELLO = struct.Struct('<QQ8s32sQQII')


class ConfigurationSession(PicoMotorSession):
    def _forbidden(self, *args, **kwargs):
        raise ProtocolFault('actuation/fault recovery forbidden during firmware update')

    arm_request = goal_request = clear_request = confirm_request = final_request = _forbidden


class MaintenanceSession(ConfigurationSession):
    """Accept the old acquisition hash solely for STOP before replacement.

    Board, correlated HELLO, ABI and motor capability remain strict. A changed
    acquisition config is precisely one reason to install a new image.
    """
    def ingest(self, frame, receipt_ns):
        if (self.hello is None and frame.kind == Kind.HELLO and self.pending_hello
                and frame.sequence == self.pending_hello[0]
                and len(frame.payload) == _HELLO.size):
            hello = Hello(*_HELLO.unpack(frame.payload))
            if hello.session_id == self.session_id and hello.board_id == self.board_id:
                self.config_sha256 = hello.config_sha256
        return super().ingest(frame, receipt_ns)

    config_request = ConfigurationSession._forbidden


class EvidenceTransport:
    def __init__(self, base, wire, *, configure):
        self.base, self.wire = base, wire
        self.parser = WireParser()
        self.allowed = {Kind.HELLO, Kind.TIME_SYNC, Kind.STOP}
        if configure:
            self.allowed.add(Kind.CONFIG)
        self.counts = {}

    def read(self, size):
        data = self.base.read(size)
        if data:
            self.wire.write(struct.pack('<BQH', 0, time.monotonic_ns(), len(data))+data)
        return data

    def write(self, data):
        written = self.base.write(data)
        for frame in self.parser.feed(data[:written]):
            if frame.kind not in self.allowed:
                raise ProtocolFault('actuation forbidden during firmware update')
            self.counts[frame.kind.name] = self.counts.get(frame.kind.name, 0)+1
        if written:
            self.wire.write(struct.pack('<BQH', 1, time.monotonic_ns(), written)+data[:written])
        return written

    def close(self):
        self.base.close()


def stopped_evidence(session, ack_observed_ns, now_ns):
    """Fresh committed output after the correlated STOP ACK, with clock bounds."""
    f = session.feedback
    if (f is None or f.state != 3 or f.flags & MOTOR_ENABLED
            or f.left_output_ppm or f.right_output_ppm or not f.output_applied_us
            or session.receipt_ns <= ack_observed_ns):
        return None
    try:
        earliest, latest = session.clock.measurement_bounds(
            f.output_applied_us, receipt_ns=session.receipt_ns, now_ns=now_ns,
            maximum_age_ns=100_000_000)
    except MappingUnavailable:
        return None
    if earliest <= ack_observed_ns:
        return None
    return dict(feedback=asdict(f), receipt_ns=session.receipt_ns,
                output_commit_bounds_ns=[earliest, latest], stop_ack_observed_ns=ack_observed_ns)


def _wait(predicate, timeout_s, description, *, interval_s=.001):
    deadline = time.monotonic()+timeout_s
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(interval_s)
    raise TimeoutError(description)


def bootsel_present(serial, sysfs=Path('/sys/bus/usb/devices'), *, accessible=False):
    for device in sysfs.iterdir():
        try:
            if ((device/'idVendor').read_text().strip() == '2e8a'
                    and (device/'idProduct').read_text().strip() == '000f'
                    and (device/'serial').read_text().strip().upper() == serial.upper()):
                if accessible:
                    bus = int((device/'busnum').read_text())
                    address = int((device/'devnum').read_text())
                    node = Path(f'/dev/bus/usb/{bus:03d}/{address:03d}')
                    return ((device/'bConfigurationValue').read_text().strip() == '1'
                            and os.access(node, os.R_OK | os.W_OK))
                return True
        except (FileNotFoundError, NotADirectoryError):
            pass
    return False


def application_check(provider, identity, out, *, configure, blob=None):
    """Exclusive USB owner, finite CONFIG/STOP-only check, no fault recovery."""
    session_type = ConfigurationSession if configure else MaintenanceSession
    session = session_type(bytes.fromhex(provider.board_id_hex), identity)
    report = {}
    with (out/'wire.bin').open('xb') as wire:
        transport = EvidenceTransport(open_pico_transport(provider), wire, configure=configure)
        owner = PicoControlOwner(transport, session)
        try:
            startup_invalid = 0

            def poll():
                nonlocal startup_invalid
                handshaken = session.hello is not None
                observation = owner.poll()
                # Opening CDC can begin midway through the preceding session's
                # last frame. Only delimiter recovery before a correlated HELLO
                # is allowed; it supplies no identity, CONFIG or STOP evidence.
                if not handshaken:
                    startup_invalid = owner.parser.invalid_frames
                if (owner.parser.invalid_frames > startup_invalid
                        or startup_invalid > 1 or owner.parser.oversized_frames):
                    raise ProtocolFault('invalid USB frame')
                return observation

            _wait(lambda: (poll(), session.hello is not None and session.feedback is not None)[1],
                  provider.ready_timeout_s, 'HELLO/feedback unavailable', interval_s=.0001)
            hello = session.hello
            report['hello'] = {**asdict(hello), 'board_id': hello.board_id.hex(),
                               'config_sha256': hello.config_sha256.hex()}
            # An armed drive is rejected even if its instantaneous output is zero.
            if session.state not in (0, 3):
                raise ProtocolFault('firmware update requires a disabled drive')
            if configure:
                if session.state != 0 or session.device_fault:
                    raise ProtocolFault(f'new firmware startup fault {session.device_fault}')

                def config_ready():
                    observation = poll()
                    if session.device_fault or not session.feedback.flags & HEALTHY:
                        raise ProtocolFault(f'new firmware acquisition fault {session.device_fault}')
                    if (not session.config_confirmed and not session.pending
                            and not session.pending_sync and not session.pending_hello):
                        session.config_request(blob, time.monotonic_ns())
                    return observation and session.config_confirmed and observation.post_commit_baseline

                _wait(config_ready, provider.ready_timeout_s, 'CONFIG/post-commit baseline unavailable',
                      interval_s=.0001)
                report['config'] = dict(revision=blob.revision, crc32=blob.crc32,
                                        length=len(blob.data), sha256=blob.sha256)
            owner.request_stop()
            ack_observed = None

            def stopped():
                nonlocal ack_observed
                poll()
                if session.last_ack and session.last_ack.request_kind == Kind.STOP and not session.pending:
                    if ack_observed is None:
                        ack_observed = time.monotonic_ns()
                        report['stop_ack'] = asdict(session.last_ack)
                    return stopped_evidence(session, ack_observed, time.monotonic_ns())
                return None

            report['stopped'] = _wait(stopped, provider.stop_timeout_s, 'fresh STOP/output evidence unavailable',
                                      interval_s=.0001)
            return report
        finally:
            report['tx_kind_counts'] = transport.counts
            report['startup_invalid_frames'] = startup_invalid
            report['mapping_revision'] = session.clock.revision
            if session.feedback is not None:
                report['last_feedback'] = asdict(session.feedback)
            (out/'application.json').write_text(json.dumps(report, indent=2)+'\n')
            owner.close()


def update(firmware, picotool, out, *, root=ROOT):
    firmware, picotool = firmware.resolve(), picotool.resolve()
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    report = dict(status='FAIL', firmware=str(firmware), errors=[],
                  motor_commands_allowed=False, automatic_retry=False)

    def run(name, *args):
        result = subprocess.run([str(picotool), *map(str, args)], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
        (out/f'{name}.log').write_text(result.stdout)
        if result.returncode:
            raise RuntimeError(f'picotool {name} failed: {result.returncode}; see {name}.log')
        return result.stdout

    try:
        resolved = ConfigResolver.for_project(root).resolve()
        provider = resolved.runtime.composition.motor_output
        if not isinstance(provider, PicoDriveConfig):
            raise ValueError('active config must select the paired Pico drive')
        serial = provider.board_id_hex.upper()
        # Preserve the exact bytes verified and loaded even if a subsequent
        # development build overwrites the original output during this run.
        firmware_bytes = firmware.read_bytes()
        firmware = out/'firmware.uf2'
        firmware.write_bytes(firmware_bytes)
        report.update(board_id=provider.board_id_hex, config_snapshot_id=resolved.snapshot_id,
                      firmware_artifact=str(firmware),
                      firmware_sha256=hashlib.sha256(firmware_bytes).hexdigest())
        info = run('firmware-info', 'info', '-a', firmware)
        if 'r2b4_pico_drive' not in info or 'pico2_w' not in info or 'RP2350' not in info:
            raise ValueError('UF2 must identify r2b4_pico_drive / pico2_w / RP2350')
        with hardware_guard(root):
            old_boot = None
            if bootsel_present(serial):
                report['entry'] = 'ALREADY_BOOTSEL_NO_APPLICATION_RUNNING'
            else:
                report['entry'] = 'APPLICATION_STOP_AND_GATED_RESET'
                before = out/'before'
                before.mkdir()
                report['before'] = application_check(provider, encoder_identity(resolved.runtime.sensor_inputs.inputs),
                                                       before, configure=False)
                old_boot = report['before']['hello']['boot_id']
                run('bootsel-request', 'reboot', '-u', '-f', '--ser', serial)
                # picotool can return zero when firmware rejects the USB reset.
                _wait(lambda: bootsel_present(serial) and not Path(provider.port).exists(),
                      5, 'MCU rejected BOOTSEL or exact device did not enumerate')
            # sysfs identity can precede USB configuration and the udev ACL.
            # Wait for access before the one-shot write, rather than retrying it.
            _wait(lambda: bootsel_present(serial, accessible=True), 5, 'BOOTSEL USB access unavailable')
            run('load-verify', 'load', '-v', firmware, '--ser', serial)
            run('reboot', 'reboot', '--ser', serial)
            _wait(lambda: Path(provider.port).exists() and not bootsel_present(serial),
                  8, 'updated application did not enumerate at configured stable identity')
            after = out/'after'
            after.mkdir()
            blob = drive_config(resolved, revision=provider.config_revision, timing=provider.timing)
            report['after'] = application_check(provider, encoder_identity(resolved.runtime.sensor_inputs.inputs),
                                                  after, configure=True, blob=blob)
            if old_boot is not None and report['after']['hello']['boot_id'] == old_boot:
                raise ProtocolFault('MCU boot identity did not change')
            report['status'] = 'PASS'
    except (Exception, KeyboardInterrupt) as error:
        report['errors'].append(f'{type(error).__name__}: {error}')
    finally:
        (out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--firmware', required=True, type=Path)
    parser.add_argument('--picotool', required=True, type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    args = parser.parse_args()
    report = update(args.firmware, args.picotool, args.output_dir)
    print(json.dumps({key: report[key] for key in ('status', 'errors')}))
    return 0 if report['status'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
