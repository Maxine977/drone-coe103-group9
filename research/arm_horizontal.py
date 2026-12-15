"""Compare actual old/new flight-image XY fusion methods on identical native states.

Fixture setup executes on the host. Only the retained production fuse method is
measured under Cortex-M3 emulation, with code-hook/unhooked equivalence checks.
"""
import argparse
import json
import math
import struct
from pathlib import Path
from research.arm_core import ArmCore,FLIGHT,HORIZONTAL_BINARIES,OPTICAL,ROOT,sha


def run_image(build,source_root,fixtures):
    metadata=json.loads((fixtures/'fixtures.json').read_text(encoding='utf-8'))
    core=ArmCore(build,profile='horizontal',source_root=source_root)
    plain=ArmCore(build,profile='horizontal',source_root=source_root,instruction_hook=False)
    version=HORIZONTAL_BINARIES[core.manifest['binary_sha256']];cases=[]
    for item in metadata['cases']:
        name=item['name'];layout=core.layout['DelayedHorizontal']
        if (layout['bytes'],layout['fields']['x'],layout['fields']['y'],core.layout['DelayedAxis']['fields']['lastReplaySteps'])!=(item['bytes'],item['x'],item['y'],item['steps']) or core.layout['DelayedAxis']['fields']['anchor']!=656:
            raise ValueError('Native/ARM fixture layout mismatch')
        before=(fixtures/(name+'-before.bin')).read_bytes();optical=(fixtures/(name+'-optical.bin')).read_bytes()
        expected=(fixtures/(name+'-'+version+'.bin')).read_bytes()
        if len(before)!=2768 or len(expected)!=2768 or len(optical)!=32:raise ValueError('Truncated fixture')
        for c in (core,plain):
            c.cpu.mem_write(c.object_address,before);c.cpu.mem_write(OPTICAL,optical)
        ok,stats=core.call('fuse',[OPTICAL]);plain_ok,_=plain.call('fuse',[OPTICAL])
        actual=bytes(core.cpu.mem_read(core.object_address,2768));unhooked=bytes(plain.cpu.mem_read(plain.object_address,2768))
        if ok!=plain_ok or actual!=unhooked:raise ValueError('Code hook changed execution: '+name)
        if ok!=item['accepted']:raise ValueError('Gate mismatch: '+name)
        if actual!=expected:
            differences=[i for i,(a,b) in enumerate(zip(actual,expected)) if a!=b]
            raise ValueError(f'ARM/native object mismatch: {name}, offsets {differences[:25]}')
        cases.append(dict(name=name,accepted=ok,stats=stats,input_sha256=sha(before+optical),output_sha256=sha(actual),uninstrumented_bytes_equal=True))
        print(json.dumps(dict(image=version,case=name,instruction_hooks=stats['instruction_hooks'],isolated_stack=stats['stack_bytes_including_arguments'])),flush=True)
    return dict(variant=version,binary_sha256=core.manifest['binary_sha256'],elf_sha256=core.manifest['image_sha256'],emulator='Unicorn '+core.ucmod.__version__,cases=cases)


def compare_outputs(fixtures,name,before_variant,after_variant,allow_float_difference):
    """Only p/v/b/P of current and anchor may change from float regrouping.

    All other bytes (including input/position history, quality and counters)
    remain exact, apart from the explicitly documented replay work counters.
    """
    meta=next(c for c in json.loads((fixtures/'fixtures.json').read_text())['cases'] if c['name']==name)
    before=(fixtures/(name+'-'+before_variant+'.bin')).read_bytes()
    after=(fixtures/(name+'-'+after_variant+'.bin')).read_bytes()
    work=set();floating=set();maximum=0.0
    for axis in (meta['x'],meta['y']):
        work.update(range(axis+meta['steps'],axis+meta['steps']+4))
        for offset in (axis,axis+656): # verified DelayedAxis DWARF anchor/current layout
            old=struct.unpack_from('<12f',before,offset);new=struct.unpack_from('<12f',after,offset)
            for a,b in zip(old,new):
                if not (math.isfinite(a) and math.isfinite(b)):raise ValueError('Nonfinite covariance/state')
                if not math.isclose(a,b,rel_tol=2e-5,abs_tol=2e-6):raise ValueError('State/covariance regrouping disagreement: '+name)
                maximum=max(maximum,abs(a-b))
            if allow_float_difference:floating.update(range(offset,offset+48))
    for i,(a,b) in enumerate(zip(before,after)):
        if i not in work and i not in floating and a!=b:raise ValueError(f'Non-numeric transaction mismatch: {name}:{i}')
    return maximum


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--before',type=Path,default=ROOT/'build/phase27-before/firmware-lto')
    p.add_argument('--before-source',type=Path,default=ROOT/'build/phase27-before/flight')
    p.add_argument('--after',type=Path,default=ROOT/'build/firmware-lto')
    p.add_argument('--after-source',type=Path,default=FLIGHT,help='explicit source root when the second image is also archived')
    p.add_argument('--fixtures',type=Path,default=ROOT/'build/phase27-paired-fixtures')
    p.add_argument('--output',type=Path,default=ROOT/'build/phase27-arm-horizontal.json');a=p.parse_args()
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.unlink(missing_ok=True)
    images=[run_image(a.before,a.before_source,a.fixtures),run_image(a.after,a.after_source,a.fixtures)]
    if images[0]['binary_sha256']==images[1]['binary_sha256']:raise ValueError('Expected different production images')
    comparison=[]
    for old,new in zip(images[0]['cases'],images[1]['cases']):
        if old['name']!=new['name'] or old['input_sha256']!=new['input_sha256'] or old['accepted']!=new['accepted']:
            raise ValueError('Incomparable input/gate')
        before=old['stats']['instruction_hooks'];after=new['stats']['instruction_hooks']
        difference=compare_outputs(a.fixtures,old['name'],images[0]['variant'],images[1]['variant'],images[1]['variant']=='factored')
        comparison.append(dict(name=old['name'],before_hooks=before,after_hooks=after,reduction_fraction=1-after/before,
                               maximum_state_covariance_difference=difference))
    report=dict(schema='g9.arm_horizontal.v1',hardware_tested=False,production_binaries=True,images=images,comparison=comparison,
        source_sha256={p.name:sha(p.read_bytes()) for p in (Path(__file__),ROOT/'research/arm_core.py',ROOT/'research/paired_fusion_native.cpp')},
        limitations=['Only fuse executes on ARM; history/position setup is native fixture data, validated against DWARF layouts.',
                     'Each image agrees byte-for-byte with its scalar/shared native transaction and its own unhooked execution.',
                     'Algebraically factored outputs permit bounded float differences in current/anchor means and covariances; all other bytes remain exact except work counters.',
                     'Logical replay counters can differ on rejection; all other state bytes must agree between scalar and shared native paths.',
                     'Instruction-hook events are not cycles/WCET; isolated stack excludes callers and interrupt nesting.'])
    a.output.write_text(json.dumps(report,indent=2),encoding='utf-8')


if __name__=='__main__':main()
