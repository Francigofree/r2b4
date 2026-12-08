#!/usr/bin/env python3
"""R2B4: rebuild and safely install Pico firmware from the current configuration.
Run on the Raspberry Pi 5 with motor power physically disconnected.
Uses the repository's existing STOP/CONFIG-only maintenance updater.
"""
import argparse
import datetime as dt
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


class UpdateError(Exception):
    pass


def run(args, root, env=None):
    print('\n> ' + ' '.join(map(str, args)), flush=True)
    subprocess.run(list(map(str, args)), cwd=root, env=env, check=True)


def project_root(explicit):
    candidates = [Path(explicit)] if explicit else [Path.cwd(), *Path(__file__).resolve().parents, Path.home() / 'project_r2b4']
    for p in candidates:
        p = p.expanduser().resolve()
        if all((p / f).is_file() for f in ('r', 'conf/fizika.json', 'tools/pico_drive_update.py', 'tools/pico_drive_config.py', 'firmware/pico_drive/CMakeLists.txt', 'firmware/pico_drive/cmake/dependencies.cmake')):
            return p
    raise UpdateError('Az R2B4 projekt könyvtára nem található. Add meg: --project-root /home/alba/project_r2b4')


def git_head(p):
    try:
        return subprocess.check_output(['git', '-C', str(p), 'rev-parse', 'HEAD'], stderr=subprocess.DEVNULL, text=True, timeout=5).strip()
    except (OSError, subprocess.SubprocessError):
        return None


def search_files(roots, name):
    seen = set()
    for root in roots:
        root = Path(root).expanduser().resolve()
        if not root.is_dir() or root in seen:
            continue
        seen.add(root)
        for path, dirs, files in os.walk(root, followlinks=False):
            dirs[:] = [d for d in dirs if d not in {'.git', '__pycache__', 'node_modules', '.cache', '.local/share/Trash', 'site-packages', 'dist-packages', '.npm', '.rustup'}]
            if name in files:
                yield Path(path) / name


def sdk_path(root, explicit):
    dep = (root / 'firmware/pico_drive/cmake/dependencies.cmake').read_text()
    def revision(name):
        m = re.search(r'set\(' + name + r'\s+([0-9a-f]{40})\)', dep)
        if not m:
            raise UpdateError(f'Nem található a repóban a rögzített verzió: {name}')
        return m.group(1)
    sdk_rev = revision('R2B4_PICO_SDK_REVISION')
    usb_rev = revision('R2B4_TINYUSB_REVISION')
    def valid(p):
        return (p / 'external/pico_sdk_import.cmake').is_file() and git_head(p) == sdk_rev and git_head(p / 'lib/tinyusb') == usb_rev
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if not valid(p):
            raise UpdateError('A megadott SDK vagy TinyUSB verziója nem egyezik a repó előírásával.')
        return p
    candidates = []
    if os.environ.get('PICO_SDK_PATH'):
        candidates.append(Path(os.environ['PICO_SDK_PATH']))
    candidates.extend([root / 'runtime/deps/pico-sdk', Path.home() / 'pico-sdk', Path('/opt/pico-sdk'), Path('/usr/local/pico-sdk')])
    for p in candidates:
        if valid(p):
            return p.resolve()
    for f in search_files([root, Path.home(), '/opt', '/usr/local'], 'pico_sdk_init.cmake'):
        if valid(f.parent):
            return f.parent.resolve()
    raise UpdateError('A megfelelő Pico SDK/TinyUSB nem található. Nem töltök le vagy módosítok függőséget automatikusan. Add meg a helyét: --sdk /elérési/út/pico-sdk')


def picotool_path(root, build, explicit):
    def valid(p):
        return p.is_file() and os.access(p, os.X_OK)
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if not valid(p):
            raise UpdateError('A megadott picotool nem futtatható.')
        return p
    # Prefer the tool built by the current pinned CMake build.
    for f in search_files([build], 'picotool'):
        if valid(f):
            return f.resolve()
    env_path = os.environ.get('PICOTOOL')
    candidates = [Path(env_path)] if env_path else []
    found = shutil.which('picotool')
    if found:
        candidates.append(Path(found))
    for p in candidates:
        if valid(p):
            return p.resolve()
    for f in search_files([root, Path.home(), '/opt', '/usr/local', '/usr/bin'], 'picotool'):
        if valid(f):
            return f.resolve()
    raise UpdateError('A picotool nem található. Add meg: --picotool /elérési/út/picotool')


def expected_steps(root):
    p = json.loads((root / 'conf/fizika.json').read_text())
    return tuple(round(p['lepes_hossz_m'] * p[key] * 1e12) for key in ('lepes_hossz_bal_szorzo', 'lepes_hossz_jobb_szorzo'))


def verify_report(report_path, expected):
    report = json.loads(report_path.read_text())
    if report.get('status') != 'PASS':
        raise UpdateError(f"A repo frissítője hibát jelzett: {report.get('errors')}")
    after = report['after']
    hello = after['hello']
    actual = (hello['left_step_pm'], hello['right_step_pm'])
    if actual != expected:
        raise UpdateError(f'Az MCU encoder-paramétere nem egyezik: {actual}, elvárt: {expected}')
    feedback = after['stopped']['feedback']
    if feedback['left_output_ppm'] != 0 or feedback['right_output_ppm'] != 0:
        raise UpdateError('Nem nulla motorkimenet. A motortáp maradjon kikapcsolva!')
    if not after.get('stop_ack') or not after.get('config'):
        raise UpdateError('Hiányzik a STOP vagy CONFIG visszaigazolása.')
    return actual, hello['config_sha256']


def main():
    parser = argparse.ArgumentParser(description='R2B4 Pico firmware automatikus frissítése a jelenlegi fizika.json alapján. Motorok tápja legyen kikapcsolva!')
    parser.add_argument('--project-root')
    parser.add_argument('--sdk', help='SDK helye, ha az automatikus keresés nem találja')
    parser.add_argument('--picotool', help='picotool helye, ha az automatikus keresés nem találja')
    parser.add_argument('--jobs', type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument('--motor-power-off', action='store_true', help='Megerősítés: a motorok tápellátása fizikailag lekapcsolva')
    args = parser.parse_args()
    work = None
    try:
        if not args.motor_power_off:
            raise UpdateError('Kapcsold le a motorok tápját (a Pico USB maradjon), majd futtasd újra --motor-power-off kapcsolóval.')
        if args.jobs < 1:
            raise UpdateError('--jobs legalább 1 legyen.')
        root = project_root(args.project_root)
        for cmd in ('git', 'cmake'):
            if not shutil.which(cmd):
                raise UpdateError(f'Hiányzó eszköz: {cmd}')
        print(f'Projekt: {root}', flush=True)
        run([root / 'r', 'rt', 'stop'], root)
        expected = expected_steps(root)
        print(f'Elvárt encoder-paraméter: bal={expected[0]}, jobb={expected[1]} pm', flush=True)
        print('Pico SDK keresése és verzióellenőrzése...', flush=True)
        sdk = sdk_path(root, args.sdk)
        print(f'SDK: {sdk}', flush=True)
        (root / 'tmp').mkdir(exist_ok=True)
        work = Path(tempfile.mkdtemp(prefix='pico_calibration_' + dt.datetime.now().strftime('%Y%m%d_%H%M%S') + '_', dir=root / 'tmp'))
        config, build, update = work / 'config', work / 'build', work / 'update'
        env = dict(os.environ, PICO_SDK_PATH=str(sdk))
        print('1/3 – Új Pico-konfiguráció készítése', flush=True)
        run([sys.executable, '-m', 'tools.pico_drive_config', '--project-root', root, '--output', config], root)
        print('2/3 – Firmware fordítása', flush=True)
        run(['cmake', '-S', root / 'firmware/pico_drive', '-B', build, '-DCMAKE_BUILD_TYPE=Release', '-DPICO_BOARD=pico2_w', '-DR2B4_PICO_FIRMWARE=ON', '-DR2B4_PICO_MOTOR_OUTPUT=ON', f'-DR2B4_CONFIG_DIR={config}'], root, env)
        run(['cmake', '--build', build, '--target', 'r2b4_pico_drive', '-j', args.jobs], root, env)
        firmware = build / 'r2b4_pico_drive.uf2'
        if not firmware.is_file() or firmware.stat().st_size == 0:
            raise UpdateError('A motorvezérlő UF2 nem készült el.')
        tool = picotool_path(root, build, args.picotool)
        if expected_steps(root) != expected:
            raise UpdateError('Fordítás közben megváltozott az encoder-kalibráció. Nem töltök fel firmware-t.')
        print(f'3/3 – Biztonságos feltöltés: {tool}', flush=True)
        run([root / 'r', 'tool', 'pico_drive_update', '--firmware', firmware, '--picotool', tool, '--output-dir', update], root)
        actual, identity = verify_report(update / 'report.json', expected)
        print(f'\nPASS – Pico frissítve. Bal/jobb: {actual[0]} / {actual[1]} pm. STOP visszaigazolva, mindkét kimenet nulla.\nSHA256: {identity}\nNaplók: {update}\nA runtime nem indul el automatikusan; a motortáp maradjon kikapcsolva a motormentes ellenőrzésig.', flush=True)
        return 0
    except (UpdateError, OSError, ValueError, KeyError, subprocess.SubprocessError) as e:
        print(f'\nFAIL – {e}\nA motortáp maradjon kikapcsolva. Nincs automatikus újrapróbálkozás.', file=sys.stderr)
        if work:
            print(f'Naplók és build: {work}', file=sys.stderr)
            report = work / 'update/report.json'
            if report.is_file():
                print(f'Frissítési jelentés: {report}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\nMegszakítva. A motortáp maradjon kikapcsolva; ne indítsd a runtime-ot ellenőrzés nélkül.', file=sys.stderr)
        return 130


if __name__ == '__main__':
    sys.exit(main())
