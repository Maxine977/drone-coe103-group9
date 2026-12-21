"""Run host verification and optionally link the STM32 firmware. Never flashes."""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import json
import os
import importlib.util
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--firmware', action='store_true', help='also link with locally installed Keil AC6')
    parser.add_argument('--optimized', action='store_true', help='also check a separate optimized/LTO host build and numerical comparison')
    args = parser.parse_args()
    if importlib.util.find_spec('numpy') is None:
        print('Research tests require NumPy: python -m pip install -r research/requirements.txt')
        return 2
    commands = [
        ['cmake', '-S', '.', '-B', 'build/host', '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Debug'],
        ['cmake', '--build', 'build/host'],
        ['ctest', '--test-dir', 'build/host', '--output-on-failure'],
        [sys.executable, '-X', 'utf8', '-m', 'unittest', 'discover', '-s', 'tests', '-p', 'test_*.py', '-v'],
    ]
    if args.optimized:
        commands.extend([
            ['cmake','-S','.','-B','build/host-lto','-G','Ninja','-DCMAKE_BUILD_TYPE=Release',
             '-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON','-DCMAKE_C_FLAGS_RELEASE=-Os -UNDEBUG','-DCMAKE_CXX_FLAGS_RELEASE=-Os -UNDEBUG'],
            ['cmake','--build','build/host-lto'],
            ['ctest','--test-dir','build/host-lto','--output-on-failure'],
            [sys.executable,'-X','utf8','tools/compare_optimized.py'],
        ])
    if args.firmware:
        commands.append([sys.executable, '-X', 'utf8', 'tools/build_firmware.py'])
        commands.append([sys.executable, '-X', 'utf8', 'tools/build_firmware.py', '--research-nav'])
        commands.append([sys.executable, '-X', 'utf8', 'tools/build_firmware.py', '--bench-capture'])
        commands.append([sys.executable, '-X', 'utf8', 'tools/build_firmware.py', '--remote'])
    results = []
    (ROOT / 'build').mkdir(exist_ok=True)
    env = os.environ.copy()
    if os.name == 'nt' and args.optimized:
        # MinGW's LTO plugin reopens intermediate files via an ANSI path.
        temp = ROOT/'build/host-lto/Temp'
        temp.mkdir(parents=True, exist_ok=True)
        env.update(TEMP=str(temp), TMP=str(temp), TMPDIR=str(temp))
    for command in commands:
        started = time.monotonic()
        try:
            result = subprocess.run(command, cwd=ROOT, env=env, text=True, encoding='utf-8', errors='replace',
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        except OSError as exc:
            result = subprocess.CompletedProcess(command, 127, str(exc))
        print(result.stdout, end='')
        results.append(dict(command=command, returncode=result.returncode,
                            seconds=round(time.monotonic() - started, 3), output=result.stdout))
        if result.returncode:
            break
    report = dict(timestamp_utc=datetime.now(timezone.utc).isoformat(), hardware_tested=False, checks=results)
    (ROOT/'build/checks.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    return 0 if len(results) == len(commands) and all(r['returncode'] == 0 for r in results) else 1

if __name__ == '__main__':
    sys.exit(main())
