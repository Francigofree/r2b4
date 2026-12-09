#!/usr/bin/env python3
"""R2B4 experimental NXP-style 3-sample PIO input filter + guarded UF2 update.

Baseline: 352886811faee4549aa4562b1949a264fafdc18b (2026-12-09).
Run on the Pi 5. GP8..11 must be physically unconnected. Motor supply OFF;
Pico USB stays connected. No ARM, GOAL, CLEAR or automatic motor test.
The original X4 counter, Gray monitor, safety logic and USB ABI stay intact.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import itertools
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

BASE = '352886811faee4549aa4562b1949a264fafdc18b'
FW = Path('firmware/pico_drive')
CMAKE = FW / 'CMakeLists.txt'
PROBE = FW / 'src/encoder_probe.c'
FILTER = FW / 'src/encoder_input_filter.pio'
HASHES = {
    CMAKE: '37c3507695d4a9c54916cb73c98ba9ea6b7e3cc3',
    PROBE: 'fa54470c1fc7c9cdcc5ed9f1169fe071ab733c0f',
    FW / 'vendor/quadrature_encoder_substep.pio': '843d3d8dd7e15fb491aa4e30d273eb8622521899',
    FW / 'src/encoder_gray_monitor.pio': 'eb1dd46ddecedf5768e0767e108658817b361427',
    Path('pico_calibration_update.py'): 'ffbb2e5e8b8d1c00e9ad530ed750b43a6c7e39ae',
    Path('tools/pico_drive_update.py'): '9975ad25dcfd223ed5ad49265ce7e4ee4f90d615',
}

# Each SM filters ONE line. All four SMs use one program and synchronized
# dividers. Each branch between JMP PIN samples takes exactly 3 SM clocks.
# Accepted output changes on the second instruction of the third sample.
PIO = '''; R2B4 NXP-style input qualification, v1: 3 consecutive samples.
; Raw GP0..3 -> PIO2 -> driven, otherwise unconnected GP8..11.
; 3 SM cycles/sample, 3 MHz SM clock -> nominal 1 us between samples.
.program encoder_input_filter
.origin 0
public low:
    jmp pin high1_path
    jmp low [1]
high1_path:
    jmp high1 [1]
high1:
    jmp pin high2_path
    jmp low [1]
high2_path:
    jmp high2 [1]
high2:
    jmp pin high_accept
    jmp low [1]
high_accept:
    set pins, 1
    jmp high
public high:
    jmp pin keep_high
    jmp low1 [1]
keep_high:
    jmp high [1]
low1:
    jmp pin keep_high
    jmp low2 [1]
low2:
    jmp pin keep_high
    set pins, 0
    jmp low
'''

INCLUDE_OLD = '#include "encoder_gray_monitor.pio.h"\n'
INCLUDE_NEW = INCLUDE_OLD + '#include "encoder_input_filter.pio.h"\n#include "hardware/clocks.h"\n'
CMAKE_OLD = '    pico_generate_pio_header(r2b4_pico_encoder_probe ${CMAKE_CURRENT_LIST_DIR}/src/encoder_gray_monitor.pio)\n'
CMAKE_NEW = CMAKE_OLD + '    pico_generate_pio_header(r2b4_pico_encoder_probe ${CMAKE_CURRENT_LIST_DIR}/src/encoder_input_filter.pio)\n'
INIT_OLD = '''    uint32_t interrupts=save_and_disable_interrupts();
    uint32_t initial_pins=gpio_get_all();
    for (uint sm=0; sm<2; ++sm) {
        pio_sm_claim(pio, sm);
        pio_sm_claim(pio1,sm);
        uint phase=(initial_pins>>(2*sm))&3u;
        quadrature_encoder_substep_program_init(pio, sm, 2*sm, r2b4_encoder_pull_up[sm],phase);
        encoder_gray_monitor_init(pio1,sm,2*sm,phase);
        pio_interrupt_clear(pio,sm); pio_interrupt_clear(pio1,sm);
    }
    pio_enable_sm_multi_mask_in_sync(pio,0,3,3);
    restore_interrupts(interrupts);
'''
INIT_NEW = '''    /* NXP-style 3-sample input qualifier; raw inputs remain GP0..3.
     * GP8..11 are reserved output/readback pads, no external connection.
     * Both existing consumers read the very same qualified signals.
     * No change to their 13-cycle timing, FIFO format or IRQ policy. */
    pio_add_program_at_offset(pio2, &encoder_input_filter_program, 0);
    uint32_t interrupts=save_and_disable_interrupts();
    uint32_t initial_pins=gpio_get_all();
    for (uint sm=0; sm<2; ++sm) {
        pio_sm_claim(pio, sm);
        pio_sm_claim(pio1,sm);
        uint phase=(initial_pins>>(2*sm))&3u;
        /* The vendor initializer temporarily selects PIO0 on the readback
         * pins. PIO2 takes output ownership below, BEFORE any SM starts. */
        quadrature_encoder_substep_program_init(pio, sm, 8+2*sm, false,phase);
        encoder_gray_monitor_init(pio1,sm,8+2*sm,phase);
        pio_interrupt_clear(pio,sm); pio_interrupt_clear(pio1,sm);
    }
    for (uint sm=0; sm<4; ++sm) {
        const uint out_pin=8+sm;
        const bool high=((initial_pins>>sm)&1u)!=0;
        pio_sm_claim(pio2,sm);
        pio_sm_config c=encoder_input_filter_program_get_default_config(0);
        sm_config_set_jmp_pin(&c,sm);
        sm_config_set_set_pins(&c,out_pin,1);
        sm_config_set_clkdiv(&c,(float)clock_get_hz(clk_sys)/3000000.0f);
        pio_sm_init(pio2,sm,high ? encoder_input_filter_offset_high
                                 : encoder_input_filter_offset_low,&c);
        pio_sm_set_pins_with_mask(pio2,sm,high ? (1u<<out_pin):0u,1u<<out_pin);
        pio_sm_set_consecutive_pindirs(pio2,sm,out_pin,1,true);
        pio_gpio_init(pio2,out_pin);
        gpio_disable_pulls(out_pin);
        gpio_set_input_enabled(out_pin,true);
    }
    /* Allow the four seeded output pads and input synchronizers to settle.
     * Motors remain LOW; no USB or positive motor authority exists yet. */
    busy_wait_us_32(2);
    /* Do not arm a build with incorrect pad routing or a driven/shorted pad. */
    if (((gpio_get_all()>>8)&15u)!=(initial_pins&15u)) {
        restore_interrupts(interrupts);
        while (true) { motor_low(); tight_loop_contents(); }
    }
    pio_enable_sm_multi_mask_in_sync(pio,0,3,3);
    pio_enable_sm_mask_in_sync(pio2,15);
    restore_interrupts(interrupts);
'''

class Error(RuntimeError):
    pass


def blob_sha(data):
    return hashlib.sha1(f'blob {len(data)}\0'.encode() + data).hexdigest()


def replace_once(data, old, new):
    if data.count(old) != 1:
        raise Error('A source patch horgonya nem egyértelmű; nincs felülírás.')
    return data.replace(old, new, 1)


def prepare(root):
    """Strict baseline check. Idempotent only for this exact patch."""
    edits = {CMAKE: [(CMAKE_OLD, CMAKE_NEW)],
             PROBE: [(INCLUDE_OLD, INCLUDE_NEW), (INIT_OLD, INIT_NEW)]}
    result = {}
    for path, digest in HASHES.items():
        data = (root / path).read_bytes()
        if path not in edits:
            if blob_sha(data) != digest:
                raise Error(f'Megváltozott ellenőrzött source: {path}. Új audit szükséges.')
            continue
        s = data.decode('utf-8')
        if blob_sha(data) != digest:
            # Accept a previous invocation only if every changed byte is ours.
            for old, new in reversed(edits[path]):
                s = replace_once(s, new, old)
            if blob_sha(s.encode()) != digest:
                raise Error(f'Megváltozott source: {path}. Új audit szükséges.')
        for old, new in edits[path]:
            s = replace_once(s, old, new)
        result[path] = s.encode()
    fp = root / FILTER
    if fp.exists() and fp.read_bytes() != PIO.encode():
        raise Error(f'Már létezik eltérő {FILTER}; nincs felülírás.')
    result[FILTER] = PIO.encode()
    h = json.loads((root / 'conf/hardver.json').read_text())
    e, m = h['encoderek'], h['motorok']
    if ([e[k] for k in ('bal_a_pin','bal_b_pin','jobb_a_pin','jobb_b_pin')] != [0,1,2,3]
            or [m[side][k] for side in ('bal_oldal','jobb_oldal') for k in ('gpio_in1','gpio_in2')] != [4,5,6,7]
            or e['count_mode'] != 'X4_BOTH_EDGES' or h['drive']['provider'] != 'pico2w'):
        raise Error('A tényleges Pico pinout/provider eltér az auditált bekötéstől.')
    return result


def atomic_write(path, data):
    tmp = path.with_name(path.name + '.r2b4-nxp-tmp')
    with tmp.open('xb') as f:
        f.write(data)
    os.replace(tmp, path)


def run(cmd, root, env=None):
    cmd = list(map(str, cmd))
    print('\n> ' + ' '.join(cmd), flush=True)
    subprocess.run(cmd, cwd=root, env=env, check=True)


def usb_capable(path):
    try:
        version = subprocess.run([str(path), 'version'], capture_output=True, text=True, timeout=5, check=True)
        help_out = subprocess.run([str(path), 'help'], capture_output=True, text=True, timeout=5, check=True)
        v = (version.stdout + version.stderr).lower()
        h = (help_out.stdout + help_out.stderr).lower()
        return ('without usb support' not in v and 'no usb support' not in v
                and re.search(r'\bload\b', h) and re.search(r'\breboot\b', h))
    except (OSError, subprocess.SubprocessError):
        return False


def select_picotool(root, work, sdk, explicit, helper, jobs):
    if explicit:
        path = Path(explicit).expanduser().resolve()
        if not usb_capable(path):
            raise Error(f'A megadott picotool nem USB-képes: {path}')
        return path
    candidates = [root / 'tmp/picotool_usb/picotool']
    if os.getenv('PICOTOOL'):
        candidates.append(Path(os.environ['PICOTOOL']))
    if shutil.which('picotool'):
        candidates.append(Path(shutil.which('picotool')))
    seen = set()
    for p in itertools.chain(candidates, helper.search_files([root / 'tmp', root / 'runtime/deps'], 'picotool')):
        p = p.resolve()
        if p not in seen and usb_capable(p):
            return p
        seen.add(p)
    # The SDK's auto-built converter may lack libusb. Rebuild the pinned
    # picotool source independently, in a NEW build directory, not in place.
    dep = (root / FW / 'cmake/dependencies.cmake').read_text()
    match = re.search(r'set\(PICOTOOL_GIT_BRANCH\s+([0-9a-f]{40})\)', dep)
    if not match:
        raise Error('A picotool rögzített verziója nem található.')
    sources = [p.parent for p in helper.search_files([work / 'build', root / 'tmp'], 'CMakeLists.txt')
               if p.parent.name == 'picotool-src']
    source = next((p for p in sources if helper.git_head(p) == match[1]), None)
    if source is None:
        raise Error('Nincs USB-képes picotool vagy megfelelő helyi picotool-src. Add meg --picotool útvonallal.')
    dest = work / 'picotool_usb'
    run(['cmake','-S',source,'-B',dest,f'-DPICO_SDK_PATH={sdk}',
         '-DPICOTOOL_NO_LIBUSB=OFF','-DCMAKE_BUILD_TYPE=Release'], root)
    run(['cmake','--build',dest,'-j',jobs], root)
    path = dest / 'picotool'
    if not usb_capable(path):
        raise Error('A fordított picotool sem USB-képes. Ellenőrizd a libusb-1.0-0-dev csomagot.')
    return path


def test_words(words, low, high):
    """Execute real pioasm words, including delays, for this tiny program."""
    if len(words) != 18 or not (0 <= low < len(words) and 0 <= high < len(words)):
        raise Error('Váratlan PIO programméret vagy entrypoint.')

    def simulate(initial, samples):
        pc, output, delay = (high if initial else low), initial, 0
        samples_seen, result = [], []
        for t in range(3 * len(samples)):
            if delay:
                delay -= 1
            else:
                if not 0 <= pc < len(words):
                    raise Error('PIO PC outside filter program')
                word = words[pc]
                opcode, arg = word >> 13, word & 255
                delay = (word >> 8) & 31
                pc += 1
                if opcode == 0:
                    cond, target = arg >> 5, arg & 31
                    if cond == 6:  # JMP PIN
                        samples_seen.append(t)
                        if samples[t // 3]:
                            pc = target
                    elif cond == 0:
                        pc = target
                    else:
                        raise Error(f'Unexpected JMP condition {cond}')
                elif opcode == 7 and (arg >> 5) == 0 and (arg & 31) in (0,1):
                    output = arg & 31  # SET PINS
                else:
                    raise Error(f'Unexpected instruction {word:#06x}')
            if t % 3 == 2:
                result.append(output)
        if samples_seen != list(range(0, 3 * len(samples), 3)):
            raise Error('A PIO mintavétel nem egyenletes (3 ciklus).')
        return result

    # Exhaust every 10-sample waveform for both initial states (2048 cases).
    for initial in (0,1):
        for pattern in range(1 << 10):
            seq = [(pattern >> i)&1 for i in range(10)]
            expected, stable, n, candidate = [], initial, 0, initial
            for value in seq:
                if value == stable:
                    n, candidate = 0, stable
                elif value == candidate:
                    n += 1
                else:
                    candidate, n = value, 1
                if n == 3:
                    stable, n = candidate, 0
                expected.append(stable)
            if simulate(initial, seq) != expected:
                raise Error(f'3-sample PIO model mismatch: {initial}, {seq}')
    # Common-clock A/B test: valid quadrature forward/reverse, rejected
    # 1/2-sample glitches, and a persistent illegal transition kept illegal.
    def phase_output(initial, phases):
        a = simulate(initial&1, [p&1 for p in phases])
        b = simulate((initial>>1)&1, [(p>>1)&1 for p in phases])
        return [x|(y<<1) for x,y in zip(a,b)]
    for sequence in ([0,2,3,1,0], [0,1,3,2,0]):
        phases = [p for p in sequence for _ in range(8)]
        got = phase_output(0, phases)
        changes = [0] + [v for i,v in enumerate(got) if i and v != got[i-1]]
        if changes != sequence:
            raise Error('X4 test failed')
    if any(phase_output(0, [0,3,3,0,0,0])):
        raise Error('Short illegal glitch passed filter')
    if phase_output(0,[0,3,3,3,3]) != [0,0,0,3,3]:
        raise Error('Persistent illegal transition was hidden')
    print('PASS: 2048 PIO waveform tests + X4 and persistent-Gray-fault tests', flush=True)


def test_assembled(build):
    headers = list(build.rglob('encoder_input_filter.pio.h'))
    if not headers:
        raise Error('A pioasm generált header hiányzik.')
    s = headers[0].read_text()
    body = s.split('program_instructions[] = {',1)[1].split('};',1)[0]
    words = [int(x,16) for x in re.findall(r'^\s*(0x[0-9a-fA-F]+)',body,re.M)]
    low = int(re.search(r'#define\s+encoder_input_filter_offset_low\s+(\d+)',s)[1])
    high = int(re.search(r'#define\s+encoder_input_filter_offset_high\s+(\d+)',s)[1])
    test_words(words, low, high)


def root_path(explicit):
    candidates = [Path(explicit)] if explicit else [Path.cwd(), *Path(__file__).resolve().parents, Path.home()/'project_r2b4']
    for p in candidates:
        p = p.expanduser().resolve()
        if (p/'pico_calibration_update.py').is_file() and (p/PROBE).is_file() and (p/'r').is_file():
            return p
    raise Error('Nem található a projekt. --project-root /home/alba/project_r2b4')


def get_helper(root):
    spec = importlib.util.spec_from_file_location('r2b4_existing_calibration',root/'pico_calibration_update.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def toolchain_bin(root, helper, explicit):
    """Find the existing ARM bare-metal compiler before editing any source."""
    def usable(p):
        p = p.expanduser().resolve()
        for name in ('arm-none-eabi-gcc', 'arm-none-eabi-g++', 'arm-none-eabi-objcopy'):
            if not (p / name).is_file() or not os.access(p / name, os.X_OK):
                return False
        try:
            target = subprocess.check_output([str(p / 'arm-none-eabi-gcc'), '-dumpmachine'],
                                              text=True, timeout=5).strip()
            return target == 'arm-none-eabi'
        except (OSError, subprocess.SubprocessError):
            return False
    candidates = []
    if explicit:
        p = Path(explicit)
        candidates = [p, p / 'bin']
    else:
        if os.getenv('PICO_TOOLCHAIN_PATH'):
            p = Path(os.environ['PICO_TOOLCHAIN_PATH'])
            candidates += [p, p / 'bin']
        gcc = shutil.which('arm-none-eabi-gcc')
        if gcc:
            candidates.append(Path(gcc).parent)
        candidates += [Path('/usr/bin'), Path('/usr/local/bin')]
    for p in candidates:
        if usable(p):
            return p.expanduser().resolve()
    if not explicit:
        for f in helper.search_files([root / 'tmp', root / 'runtime/deps', Path.home(), '/opt', '/usr/local', '/tmp'], 'arm-none-eabi-gcc'):
            if usable(f.parent):
                return f.parent.resolve()
    raise Error('ARM keresztfordító nem található. Add meg --toolchain /útvonal/bin vagy telepítsd: sudo apt install gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib build-essential')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--project-root')
    p.add_argument('--sdk')
    p.add_argument('--toolchain',help='ARM toolchain gyökérkönyvtár vagy bin könyvtár')
    p.add_argument('--picotool')
    p.add_argument('--jobs',type=int,default=min(4,os.cpu_count() or 1))
    p.add_argument('--build-only',action='store_true',help='Source patch, build and PIO tests only; no USB access')
    p.add_argument('--motor-power-off',action='store_true')
    p.add_argument('--gp8-11-free',action='store_true',help='Confirm GP8..11 physically unconnected')
    a = p.parse_args()
    work, originals, edits = None, {}, {}
    update_started = False
    try:
        if a.jobs < 1:
            raise Error('--jobs >= 1')
        if not a.build_only and not (a.motor_power_off and a.gp8_11_free):
            raise Error('Motortáp fizikailag OFF; GP8–11 üres; Pico USB ON. Add meg: --motor-power-off --gp8-11-free')
        root = root_path(a.project_root)
        edits = prepare(root)
        helper = get_helper(root)
        sdk = helper.sdk_path(root,a.sdk)
        toolchain = toolchain_bin(root, helper, a.toolchain)
        if not shutil.which('make') or not shutil.which('cmake'):
            raise Error('Hiányzik make vagy cmake. Telepítés: sudo apt install build-essential cmake')
        expected = helper.expected_steps(root)
        config_paths = [root/'conf'/name for name in ('hardver.json','fizika.json','speed_map.json','vezerles.json')]
        config_hashes = {path: hashlib.sha256(path.read_bytes()).hexdigest() for path in config_paths}
        if not a.build_only:
            run([root/'r','rt','stop'],root)
        (root/'tmp').mkdir(exist_ok=True)
        work = Path(tempfile.mkdtemp(prefix='pico_nxp_filter_',dir=root/'tmp'))
        print(f'Projekt: {root}\nSDK: {sdk}\nARM toolchain: {toolchain}\nEvidence: {work}',flush=True)
        # Save exact originals and generated patch before touching any source.
        for path, content in edits.items():
            target = root/path
            old = target.read_bytes() if target.exists() else None
            if old == content:
                continue
            originals[path] = old
            backup = work/'source_before'/path
            if old is not None:
                backup.parent.mkdir(parents=True,exist_ok=True)
                backup.write_bytes(old)
            after = work/'source_after'/path
            after.parent.mkdir(parents=True,exist_ok=True)
            after.write_bytes(content)
            atomic_write(target,content)
        config, build, update = work/'config',work/'build',work/'update'
        env = dict(os.environ, PICO_SDK_PATH=str(sdk), PATH=str(toolchain) + os.pathsep + os.environ.get('PATH', ''))
        env.pop('PICO_TOOLCHAIN_PATH', None)
        run([sys.executable,'-m','tools.pico_drive_config','--project-root',root,'--output',config],root)
        run(['cmake','-S',root/FW,'-B',build,'-DCMAKE_BUILD_TYPE=Release','-DPICO_BOARD=pico2_w',
             '-DR2B4_PICO_FIRMWARE=ON','-DR2B4_PICO_MOTOR_OUTPUT=ON',f'-DR2B4_CONFIG_DIR={config}'],root,env)
        run(['cmake','--build',build,'--target','r2b4_pico_drive','-j',a.jobs],root,env)
        firmware = build/'r2b4_pico_drive.uf2'
        if not firmware.is_file() or firmware.stat().st_size == 0:
            raise Error('UF2 hiányzik')
        test_assembled(build)
        if (helper.expected_steps(root) != expected or prepare(root) != edits
                or any((root/path).read_bytes() != content for path,content in edits.items())
                or any(hashlib.sha256(path.read_bytes()).hexdigest() != digest
                       for path,digest in config_hashes.items())):
            raise Error('A konfiguráció/source megváltozott a build során.')
        meta = {'baseline':BASE,'filter':'3 consecutive samples per pin','nominal_sample_us':1,
                'raw_gpio':[0,1,2,3],'readback_gpio':[8,9,10,11],
                'toolchain_bin':str(toolchain),
                'uf2_sha256':hashlib.sha256(firmware.read_bytes()).hexdigest(),
                'firmware':str(firmware),'physical_validation':'NOT_RUN'}
        (work/'filter_build.json').write_text(json.dumps(meta,indent=2)+'\n')
        if a.build_only:
            print(f'PASS – build + PIO model; nincs USB feltöltés. UF2: {firmware}',flush=True)
            return 0
        tool = select_picotool(root,work,sdk,a.picotool,helper,a.jobs)
        print(f'USB-képes picotool: {tool}',flush=True)
        # The repository updater handles exact serial, STOP, gated BOOTSEL,
        # one verified load, reboot, fresh CONFIG and correlated STOP/zero.
        if (any((root/path).read_bytes() != content for path,content in edits.items())
                or any(hashlib.sha256(path.read_bytes()).hexdigest() != digest
                       for path,digest in config_hashes.items())):
            raise Error('A konfiguráció/source megváltozott a feltöltés előtt.')
        update_started = True
        run([root/'r','tool','pico_drive_update','--firmware',firmware,'--picotool',tool,'--output-dir',update],root)
        actual, identity = helper.verify_report(update/'report.json',expected)
        print(f'\nPASS – feltöltés és STOP/0 PWM ellenőrzése. Encoder: {actual} pm/count.\n'
              f'Config identity: {identity}\nEvidence: {work}\n'
              'Motortáp maradjon OFF; kézi forgatás/encoder ellenőrzés következik.\n'
              'A runtime nem indul automatikusan. Fizikai zajszűrés még nem validált.',flush=True)
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        print(f'\nFAIL: {type(exc).__name__}: {exc}',file=sys.stderr)
        if not update_started:
            for path, old in originals.items():
                target = root/path
                try:
                    if target.read_bytes() != edits[path]:
                        print(f'Nem állítom vissza az időközben változott fájlt: {path}',file=sys.stderr)
                        continue
                    if old is None:
                        target.unlink()
                    else:
                        atomic_write(target,old)
                except OSError as restore_error:
                    print(f'Visszaállítási hiba: {restore_error}',file=sys.stderr)
        else:
            print('A feltöltés elkezdődött: a source-t nem állítom automatikusan vissza.',file=sys.stderr)
        if work:
            print(f'Evidence/backup: {work}',file=sys.stderr)
        print('Motortáp maradjon OFF. Nincs automatikus újrapróbálkozás vagy runtime indítás.',file=sys.stderr)
        return 130 if isinstance(exc,KeyboardInterrupt) else 1


if __name__ == '__main__':
    raise SystemExit(main())
