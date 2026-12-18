"""Generate Pico encoder settings and optional offline drive CONFIG; no device I/O."""
from __future__ import annotations
import argparse
import json
from dataclasses import asdict
from pathlib import Path
from r2b4_orchestration.config import ConfigResolver
from v3.adapters.pico_drive_config import PicoTiming, drive_config
from v3.pico_config import PicoDriveConfig, encoder_identity


def generate(project_root: Path, output: Path, *, drive_revision: int | None = None) -> Path:
    resolved = ConfigResolver.for_project(project_root).resolve()
    inputs = resolved.runtime.sensor_inputs.inputs
    encoder = inputs.encoder_backend
    channels = inputs.encoder_counter
    settings = {
        'count_mode': 'X4_BOTH_EDGES',
        'metres_per_count': [encoder.left_step_distance_m, encoder.right_step_distance_m],
        'polarity': [(1 if ch.forward_b_level else -1) * (-1 if ch.invert else 1)
                     for ch in (channels.left, channels.right)],
        'pull_up': [channels.left.pull_up, channels.right.pull_up],
        'motor_output_authority': False,
    }
    revision = encoder_identity(inputs).hex()
    provider = resolved.runtime.composition.motor_output
    timing = provider.timing if isinstance(provider,PicoDriveConfig) else PicoTiming()
    # Initialization policy for the motor-disabled control image. It is never
    # an applied CONFIG: the endpoint still requires the host transaction.
    bootstrap = drive_config(resolved, revision=1, timing=timing)
    drive = None if drive_revision is None else drive_config(resolved, revision=drive_revision, timing=timing)
    output.mkdir(parents=True, exist_ok=True)
    target = output / 'pico_encoder_config.h'
    target.write_text(
        '/* Generated from ConfigResolver. Measurement image: motor output disabled. */\n'
        '#ifndef R2B4_PICO_ENCODER_CONFIG_H\n#define R2B4_PICO_ENCODER_CONFIG_H\n#include <stdbool.h>\n#include <stdint.h>\n'
        f'#define R2B4_CONFIG_SHA256 "{revision}"\n'
        '#define R2B4_CONFIG_SHA256_BYTES {'+', '.join(f'0x{b:02x}' for b in bytes.fromhex(revision))+'}\n'
        f'static const double r2b4_metres_per_count[2] = {{{settings["metres_per_count"][0]:.17g}, {settings["metres_per_count"][1]:.17g}}};\n'
        f'static const uint64_t r2b4_step_pm[2] = {{{round(settings["metres_per_count"][0]*1e12)}, {round(settings["metres_per_count"][1]*1e12)}}};\n'
        f'static const int r2b4_encoder_polarity[2] = {{{settings["polarity"][0]}, {settings["polarity"][1]}}};\n'
        f'static const bool r2b4_encoder_pull_up[2] = {{{str(settings["pull_up"][0]).lower()}, {str(settings["pull_up"][1]).lower()}}};\n'
        '#endif\n', encoding='utf-8')
    (output / 'pico_drive_bootstrap.h').write_text(
        '/* Generated initialization policy; no CONFIG approval or motor authority. */\n'
        '#ifndef R2B4_PICO_DRIVE_BOOTSTRAP_H\n#define R2B4_PICO_DRIVE_BOOTSTRAP_H\n'
        '#include <stdint.h>\nstatic const uint8_t r2b4_drive_bootstrap[] = {\n'
        + ',\n'.join(','.join(f'0x{b:02x}' for b in bootstrap.data[i:i+16])
                    for i in range(0, len(bootstrap.data), 16)) + '\n};\n#endif\n', encoding='utf-8')
    if drive is not None:
        (output / 'pico_drive_config.bin').write_bytes(drive.data)
        (output / 'pico_drive_config.json').write_text(json.dumps({
            'schema': 'DRC1', 'revision': drive.revision, 'crc32': drive.crc32,
            'sha256': drive.sha256, 'length': len(drive.data),
            'timing_us': asdict(timing), 'authority': 'OFFLINE_CONTROL_MODEL',
            'motor_output_authority': False,
        }, sort_keys=True, indent=2)+'\n', encoding='utf-8')
    return target


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project-root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--drive-revision', type=int,
                        help='also generate the DRC1 offline model blob at this positive revision')
    args = parser.parse_args()
    print(generate(args.project_root, args.output, drive_revision=args.drive_revision))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
