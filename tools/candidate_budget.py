"""Retain the delayed-horizontal candidate in a NON-FLIGHT link resource probe.

Uses verified existing normal-build objects; does not compile/flash a flight
variant or emit BIN/HEX. If the real scatter limit fails, a separately named
128KiB diagnostic map quantifies the deficit without changing board limits.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

ROOT=Path(__file__).resolve().parents[1]
FLIGHT=ROOT/'work/自主飞行程序'


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build',type=Path,default=ROOT/'build/firmware-lto')
    parser.add_argument('--output',type=Path,default=ROOT/'build/candidate-budget')
    parser.add_argument('--compiler-root',type=Path,default=Path(os.environ.get('LOCALAPPDATA',''))/'Keil_v5/ARM/ARMCLANG')
    args=parser.parse_args(argv);build=args.build.resolve();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    manifest_path=build/'manifest.json';manifest=json.loads(manifest_path.read_text(encoding='utf-8'))
    if manifest['build_mode']!='flight':raise ValueError('Probe requires the normal flight build')
    for group in ('sources_sha256','headers_sha256'):
        for relative,digest in manifest[group].items():
            path=Path(relative.replace('\\','/'))
            if sha(FLIGHT/path)!=digest or sha(build/'inputs'/path)!=digest:raise ValueError('Stale input: '+relative)
    if sha(FLIGHT/'Project.uvprojx')!=manifest['project_sha256']:raise ValueError('Stale project')
    scatter=ROOT/'firmware/stm32f103c8.sct'
    if sha(scatter)!=manifest['scatter_sha256']:raise ValueError('Stale scatter')
    if sha(build/'drone.bin')!=manifest['binary_sha256']:raise ValueError('Stale normal binary')
    objects=[build/f'{i:03d}_{Path(relative.replace(chr(92),chr(47))).stem}.o' for i,relative in enumerate(manifest['sources_sha256'])]
    if not all(obj.is_file() for obj in objects):raise ValueError('Missing object; rebuild normally')
    for obj in objects:
        expected=manifest.get('objects_sha256',{}).get(obj.name)
        if expected is not None and sha(obj)!=expected:raise ValueError('Stale object: '+obj.name)
    lto=manifest.get('optimization',{}).get('lto',False)
    bins=args.compiler_root/'bin';log=[]
    def run(command,check=True):
        result=subprocess.run(list(map(str,command)),cwd=out,text=True,encoding='utf-8',errors='replace',capture_output=True)
        log.append(dict(command=list(map(str,command)),returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
        (out/'commands.json').write_text(json.dumps(log,indent=2),encoding='utf-8')
        if check and result.returncode:raise RuntimeError(result.stdout+result.stderr)
        return result
    source=ROOT/'research/delayed_horizontal_budget.cpp';probe=out/'candidate_probe.o'
    run([bins/'armclang.exe','--target=arm-arm-none-eabi','-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-Oz','-g',
         '-ffunction-sections','-fdata-sections','-fshort-enums','-fshort-wchar','-funsigned-char','-D__MICROLIB',
         '-std=c++98','-fno-exceptions','-fno-rtti','-fno-threadsafe-statics','-I'+str(build/'inputs/User/Core'),'-c',source,'-o',probe])
    def link(name,layout):
        return run([bins/'armlink.exe','--cpu=Cortex-M3','--library_type=microlib','--strict','--scatter',layout,
            '--entry=Reset_Handler','--map','--symbols','--info=sizes,totals,unused','--callgraph',
            '--keep='+probe.name+'(*)','--list',out/(name+'.map'),'--output',out/(name+'.axf'),*(['--lto'] if lto else []),*objects,probe],False)
    real=link('real_limit_NONFLIGHT',scatter);fit=real.returncode==0;name='real_limit_NONFLIGHT'
    if not fit:
        # Failures unrelated to capacity must not be mistaken for a size result.
        codes=set(re.findall(r'Error: (L\d+E):',real.stdout+real.stderr))
        if not codes or not codes.issubset({'L6406E','L6407E','L6220E','L6221E'}):raise RuntimeError(real.stdout+real.stderr)
        text=scatter.read_text(encoding='utf-8')
        if text.count('0x0000F800')!=2:raise ValueError('Unexpected region limits')
        diagnostic=out/'NONFLIGHT_128KiB_DIAGNOSTIC.sct'
        diagnostic.write_text('; NOT FOR HARDWARE: size diagnostic only\n'+text.replace('0x0000F800','0x00020000'),encoding='utf-8')
        name='expanded_diagnostic_NONFLIGHT';expanded=link(name,diagnostic)
        if expanded.returncode:raise RuntimeError(expanded.stdout+expanded.stderr)
    sizes=run([bins/'fromelf.exe','--text','-z',out/(name+'.axf')]).stdout
    map_text=(out/(name+'.map')).read_text(encoding='utf-8',errors='replace')
    code_region=re.search(r'Execution Region ER_IROM1[^\r\n]*Size: (0x[0-9a-f]+)',map_text,re.I)
    load_region=re.search(r'Load Region LR_IROM1[^\r\n]*Size: (0x[0-9a-f]+)',map_text,re.I)
    # LLVM bitcode has no final per-object machine-code size before the link.
    object_sizes={} if lto else {obj.stem:run([bins/'fromelf.exe','--text','-z',obj]).stdout for obj in objects if obj.stem.endswith(('DelayedAxis','FlowGeometry','DelayedHorizontal'))}
    rom=re.search(r'^\s*(\d+)\s+\d+\s+(\d+)\s+(\d+)\s+0\s+0\s+ROM Totals',sizes,re.M)
    unplaced=re.search(r'aggregate size (0x[0-9a-f]+) bytes',real.stdout+real.stderr,re.I)
    report=dict(schema='g9.candidate_resource_probe.v1',flight_image=False,hardware_tested=False,
        fits_existing_image=fit,lto=lto,probe_compiled_with_lto=False,
        available_load_bytes=0xf800,execution_code_bytes=int(code_region[1],16) if code_region else None,
        uncompressed_map_load_bytes=int(load_region[1],16) if load_region else None,
        compressed_rom_bytes=sum(map(int,rom.groups())) if rom else None,
        real_link_unplaced_bytes=int(unplaced[1],16) if unplaced else 0,sizes=sizes,candidate_object_sizes=object_sizes,
        normal_manifest_sha256=sha(manifest_path),probe_source_sha256=sha(source),
        object_sha256={str(obj.relative_to(ROOT)):sha(obj) for obj in objects},
        limitations=['Additive retention probe includes original estimator and a real candidate instance.',
                     'This tool appends an extra probe instance. Since phase22 the base flight image already integrates the candidate; this is no longer the runtime integration budget.',
                     'Static callgraph is not a measured stack high-water mark or Cortex-M3 WCET.',
                     'No BIN/HEX produced; expanded diagnostic region is NOT the STM32F103C8 capacity.'])
    if report['execution_code_bytes'] is not None:report['code_headroom_bytes']=0xf800-report['execution_code_bytes']
    if report['compressed_rom_bytes'] is not None:report['compressed_rom_headroom_bytes']=0xf800-report['compressed_rom_bytes']
    (out/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k not in ('object_sha256','candidate_object_sizes')},indent=2));return 0


if __name__=='__main__':raise SystemExit(main())
