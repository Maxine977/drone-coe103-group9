"""Build and LINK the existing flight project with Keil AC6, without flashing.

Invocations use argument arrays, never shell interpolation. Staging handles Unicode
paths in legacy ARMASM and the Windows assembler. Source bytes are not changed.
"""
from __future__ import annotations
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
try:
    from .firmware_image import verify_files
except ImportError:
    from firmware_image import verify_files

ROOT = Path(__file__).resolve().parents[1]
FLIGHT = ROOT / 'work' / '自主飞行程序'

def verify_stack_layout(map_path):
    text=map_path.read_text(encoding='utf-8',errors='replace')
    required=(r'__stack_base\s+0x20004400\b',r'__initial_sp\s+0x20005000\b',
              r'Execution Region RW_STACK[^\r\n]*Base: 0x20004400[^\r\n]*Size: 0x00000c00[^\r\n]*UNINIT')
    if not all(re.search(pattern,text,re.IGNORECASE) for pattern in required):
        raise RuntimeError('Stack layout must reserve 0x20004400..0x20005000 as UNINIT; watermark would be invalid')
    return dict(base='0x20004400',top='0x20005000',bytes=3072,uninit=True,verified_from='linker_map')

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-j', '--jobs', type=int, default=min(8, os.cpu_count() or 1), help='parallel compiler processes')
    parser.add_argument('--compiler-root', type=Path, default=Path(os.environ.get('LOCALAPPDATA', '')) / 'Keil_v5/ARM/ARMCLANG')
    parser.add_argument('--output', type=Path)
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--remote', action='store_true', help='paired STM32 handheld controller')
    target.add_argument('--bench-capture', action='store_true', help='motors-disabled 921600-baud wired capture image, separate output directory')
    target.add_argument('--research-nav', action='store_true', help='flight image for the delayed navigation worker')
    optimization=parser.add_mutually_exclusive_group()
    optimization.add_argument('--lto', dest='lto', action='store_true', help='AC6 link-time optimization (default, required for flight Flash budget)')
    optimization.add_argument('--no-lto', dest='lto', action='store_false', help='diagnostic build only; flight image may exceed reserved Flash')
    parser.set_defaults(lto=True)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    folder=('build/remote' if args.remote else 'build/bench-capture' if args.bench_capture else 'build/research-nav' if args.research_nav else 'build/firmware')+('-lto' if args.lto else '-no-lto')
    out = (args.output or ROOT / folder).resolve()
    out.mkdir(parents=True, exist_ok=True)
    # Only a completed build may advertise a verified manifest.
    (out / 'manifest.json').unlink(missing_ok=True)
    stage = out / 'inputs'
    remote = ROOT/'work'/'遥控器程序'
    for folder in ['Start', 'Library', 'User', 'System', 'Hardware', 'Module']:
        if args.remote and folder == 'Module': continue
        root = remote if args.remote and folder in ('Hardware','System','User') else FLIGHT
        shutil.copytree(root / folder, stage / folder, dirs_exist_ok=True)
    if args.remote:
        shutil.copy2(FLIGHT/'User/Pair.h',stage/'User')
        shutil.copy2(FLIGHT/'System/PlatformIntrinsics.c',stage/'System')
    project = ET.parse(FLIGHT / 'Project.uvprojx')
    paths = [Path(x.text.replace('\\', '/')) for x in project.findall('.//FilePath') if x.text]
    sources = sorted({p for p in paths if p.suffix.lower() in ('.c', '.cpp', '.s')})
    # AC6 uses modern intrinsic definitions; the old CMSIS .c has invalid naked C bodies.
    sources = [p for p in sources if p.name != 'core_cm3.c']
    if Path('System/PlatformIntrinsics.c') not in sources:
        sources.append(Path('System/PlatformIntrinsics.c'))
    for p in sorted((FLIGHT / 'User/Core').glob('*.cpp')):
        if p.name != 'Baseline.cpp':
            relative = p.relative_to(FLIGHT)
            if relative not in sources:
                sources.append(relative)
    if args.remote:
        sources = [p for p in sources if p.parts[0] in ('Start','Library')]
        sources += sorted(p.relative_to(stage) for d in ('User','System','Hardware')
                          for p in (stage/d).glob('*.c'))
    manifest = {str(p): hashlib.sha256((stage / p).read_bytes()).hexdigest() for p in sources}
    headers = {str(p.relative_to(stage)):hashlib.sha256(p.read_bytes()).hexdigest() for p in stage.rglob('*') if p.suffix in ('.h','.hpp')}
    definitions = [] if args.remote else ['-DG9_BENCH_CAPTURE=1'] if args.bench_capture else ['-DG9_SYNCHRONOUS_DELAYED=0']
    if not (args.remote or args.bench_capture or args.research_nav):
        definitions.append('-DG9_COMPACT_NAV=1')
    elif args.research_nav:
        definitions.append('-DG9_DELAYED_NAV=1')
    log_path = out / 'build.log'
    # AC6 LTO can fail to reopen temporary objects under a non-ASCII user profile.
    env = os.environ.copy()
    if os.name == 'nt' and args.lto:
        temp = out / 'Temp'
        temp.mkdir(exist_ok=True)
        env.update(TEMP=str(temp), TMP=str(temp))
    with log_path.open('w', encoding='utf-8') as log:
        def execute(command):
            return subprocess.run(command, cwd=out, env=env, text=True, encoding='utf-8', errors='replace',
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

        def record(command, r):
            log.write(' '.join(command) + '\n' + r.stdout + '\n')
            log.flush()
            if r.returncode:
                print(r.stdout)
                raise RuntimeError(f'{Path(command[0]).name} failed: {r.returncode}; see {log_path}')
            if 'warning:' in r.stdout or 'Warning:' in r.stdout:
                print(r.stdout.strip())
            return r.stdout

        def run(command):
            return record(command, execute(command))

        bins = args.compiler_root / 'bin'
        cc, asm, link, convert = [str(bins / n) for n in ['armclang.exe', 'armasm.exe', 'armlink.exe', 'fromelf.exe']]
        version = run([cc, '--version'])
        includes = ['-I' + str(stage / p) for p in ['Start', 'Library', 'User', 'User/Core', 'System', 'Hardware', 'Module']]
        commands = []
        objects = []
        for n, source in enumerate(sources):
            obj = out / f'{n:03d}_{source.stem}.o'
            if source.suffix.lower() == '.s':
                commands.append([asm, '--cpu', 'Cortex-M3', '--apcs=interwork', '--pd', '__MICROLIB SETA 1', '-o', str(obj), str(stage/source)])
            else:
                flags = ['-std=c++98', '-fno-exceptions', '-fno-rtti', '-fno-threadsafe-statics'] if source.suffix == '.cpp' else ['-std=c99']
                if args.lto:flags.append('-flto')
                commands.append([cc, '--target=arm-arm-none-eabi', '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft', '-Oz', '-fno-math-errno', '-fno-unroll-loops', '-g',
                     '-ffunction-sections', '-fdata-sections', '-fshort-enums', '-fshort-wchar', '-funsigned-char',
                     '-DSTM32F10X_MD', '-DUSE_STDPERIPH_DRIVER', '-D__MICROLIB', *definitions, *flags, *includes,
                     '-c', str(stage/source), '-o', str(obj)])
            objects.append(str(obj))

        # Compile independent objects concurrently. Preserve link and log order.
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for command, result in zip(commands, pool.map(execute, commands)):
                record(command, result)

        image = out / ('remote.axf' if args.remote else 'drone.axf')
        map_path = image.with_suffix('.map')
        scatter = ROOT / 'firmware/stm32f103c8.sct'
        summary = run([link, '--cpu=Cortex-M3', '--library_type=microlib', '--strict', '--scatter', str(scatter),
                       '--entry=Reset_Handler', '--map', '--symbols', '--info=sizes,totals,unused,veneers', '--callgraph',
                       '--list', str(map_path), '--output', str(image), *(['--lto'] if args.lto else []), *objects])
        stack_layout=verify_stack_layout(map_path)
        run([convert, '--i32combined', '--output', str(image.with_suffix('.hex')), str(image)])
        run([convert, '--bin', '--output', str(image.with_suffix('.bin')), str(image)])
        image_validation=verify_files(image.with_suffix('.bin'),map_path,stage/'Start/startup_stm32f10x_md.s',
                                      **({'active_irqs':('TIM1_UP_IRQHandler',)} if args.remote else {}))
        sizes = run([convert, '--text', '-z', str(image)])
        used = image.with_suffix('.bin').stat().st_size
        reserve = 0xf800 - used
        print(f'Flash {used}/63488 bytes, {reserve} bytes free before parameter journal')
        (out/'manifest.json').write_text(json.dumps({'compiler': version, 'sources_sha256': manifest,'headers_sha256':headers,
            'optimization':dict(compile='-Oz -fno-math-errno -fno-unroll-loops',lto=args.lto,fast_math=False,jobs=args.jobs),
            'objects_sha256':{Path(p).name:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in objects},
            'flash':dict(used_bytes=used, free_bytes=reserve, code_limit=0x0800F800),
            'navigation_profile':'delayed' if args.research_nav else 'synchronous' if not (args.remote or args.bench_capture) else None,
            'build_mode':'remote' if args.remote else 'bench_capture_motors_disabled' if args.bench_capture else 'flight','definitions':definitions,
            'capture_format':dict(magic='G9CP',version=2,packet_bytes=96,baud=921600,snapshot_hz=500) if args.bench_capture else None,
            'scatter_sha256':hashlib.sha256(scatter.read_bytes()).hexdigest(),
            'stack_layout':stack_layout,
            'image_validation':image_validation,
            'project_sha256':hashlib.sha256((FLIGHT/'Project.uvprojx').read_bytes()).hexdigest(),
            'binary_sha256':hashlib.sha256((image.with_suffix('.bin')).read_bytes()).hexdigest(),
            'image_sha256': hashlib.sha256(image.read_bytes()).hexdigest(), 'sizes': sizes}, ensure_ascii=False, indent=2), encoding='utf-8')
        print(sizes)
        print(f'Linked {image}; parameter page excluded by scatter file. No hardware flashed.')
    return 0

if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, OSError) as e:
        print(e, file=sys.stderr)
        sys.exit(1)
