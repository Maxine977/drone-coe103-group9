"""Reproduce successful-access hook discrepancies; this is NOT a performance report."""
import argparse
import json
from pathlib import Path
from research.arm_core import ArmCore, OBJECT, ROOT, FLIGHT, fixtures, sha


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'build/phase25-hook-probe.json')
    parser.add_argument('--build',type=Path,default=ROOT/'build/firmware-lto')
    parser.add_argument('--source-root',type=Path,default=FLIGHT)
    args=parser.parse_args();results=[]
    for workload,commands in (('nested_softfloat',['P 8 1']),('position_replay',next(fixtures())[2])):
        for mode in ('none','code','read','write','combined','separate'):
            c=ArmCore(args.build,instruction_hook=mode!='none',source_root=args.source_root);u=c.ucmod
            noop=lambda *args: None
            if mode in ('read','separate'):c.cpu.hook_add(u.UC_HOOK_MEM_READ,noop)
            if mode in ('write','separate'):c.cpu.hook_add(u.UC_HOOK_MEM_WRITE,noop)
            if mode=='combined':c.cpu.hook_add(u.UC_HOOK_MEM_READ|u.UC_HOOK_MEM_WRITE,noop)
            record=dict(workload=workload,mode=mode);index=-1
            try:
                c.call('reset',[OBJECT,0,0,0])
                for index,command in enumerate(commands):row,trace=c.event(command)
                record.update(final_row=row,last_event_hooks=trace['instruction_hooks'],completed=True)
            except RuntimeError as error:record.update(completed=False,error=str(error),event_index=index)
            results.append(record)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    report=dict(purpose='Emulator instrumentation diagnostic, not firmware correctness or timing evidence',
                binary_sha256=c.manifest['binary_sha256'],unicorn_version=u.__version__,
                tool_sha256=sha(Path(__file__).read_bytes()),results=results)
    args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
