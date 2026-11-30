"""Generate the motor-disabled Pico encoder probe's config; no device I/O."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
from v3.config import ConfigResolver


def generate(project_root: Path, output: Path) -> Path:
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
    revision = hashlib.sha256(json.dumps(settings, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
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
    return target


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project-root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    print(generate(args.project_root, args.output))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
