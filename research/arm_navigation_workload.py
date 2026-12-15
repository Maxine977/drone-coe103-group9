"""Execute selected fusion batches captured from actual main under the flight BIN.

Selection favors replay work, retained positions and multiple calls. This is
observed partial workload, never a certified worst-case path or ISR duration.
"""
import argparse
import csv
import heapq
import json
from pathlib import Path
from research.arm_core import ArmCore,OPTICAL,ROOT,sha
from sim.navigation_capture import decode_record,RECORD_BYTES,MAX_BYTES,file_hash


def select_batches(directory,limit):
    report=json.loads((directory/'manifest.json').read_text())
    if not report['complete'] or report['record_bytes']!=RECORD_BYTES:raise ValueError('Incomplete/unsupported capture')
    if type(report.get('records')) is not int or not 0<report['records']<=MAX_BYTES//RECORD_BYTES:raise ValueError('Capture contains no fusion transactions or exceeds the size bound')
    if (directory/'fusions.bin').stat().st_size!=report['records']*RECORD_BYTES:raise ValueError('Capture length mismatch')
    if set(report['files'])!={'fusions.bin','steps.csv'}:raise ValueError('Unsupported capture file set')
    for name,h in report['files'].items():
        if file_hash(directory/name)!=h:raise ValueError('Capture hash mismatch')
    heap=[];batch=[];last=None;total=0
    def keep(items):
        if not items:return
        key=(sum(i[0]['replays'] for i in items),len(items),sum(i[0]['positions'] for i in items),items[0][0]['now'])
        if len(heap)<limit:heapq.heappush(heap,(key,items))
        elif key>heap[0][0]:heapq.heapreplace(heap,(key,items))
    with (directory/'fusions.bin').open('rb') as f:
        while True:
            raw=f.read(RECORD_BYTES)
            if not raw:break
            record=decode_record(raw);now=record[0]['now'];total+=1
            if last is not None and now!=last:keep(batch);batch=[]
            if last is not None and now<last:raise ValueError('Non-monotonic virtual time')
            batch.append(record);last=now
            if len(batch)>4:raise ValueError('Capture exceeds bounded native ring')
    keep(batch)
    if not total:raise ValueError('Capture contains no fusion transactions')
    if total!=report['records']:raise ValueError('Capture record count mismatch')
    return report,[items for _,items in sorted(heap,reverse=True)]


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('capture',type=Path)
    p.add_argument('--batches',type=int,default=16);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if not 1<=a.batches<=128:p.error('batches must be 1..128')
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.unlink(missing_ok=True)
    capture,batches=select_batches(a.capture,a.batches)
    core=ArmCore(profile='horizontal');plain=ArmCore(profile='horizontal',instruction_hook=False)
    with (a.capture/'steps.csv').open() as f:steps={int(r['time_ms']):r for r in csv.DictReader(f)}
    results=[]
    for batch in batches:
        traces=[]
        for meta,before,optical,after in batch:
            layout=core.layout['DelayedHorizontal']['fields']
            if (meta['x_offset'],meta['y_offset'],meta['replay_offset'])!=(layout['x'],layout['y'],core.layout['DelayedAxis']['fields']['lastReplaySteps']):raise ValueError('Host/ARM layout mismatch')
            for cpu in (core,plain):cpu.cpu.mem_write(cpu.object_address,before);cpu.cpu.mem_write(OPTICAL,optical)
            accepted,stats=core.call('fuse',[OPTICAL]);other,_=plain.call('fuse',[OPTICAL])
            actual=bytes(core.cpu.mem_read(core.object_address,2768));unhooked=bytes(plain.cpu.mem_read(plain.object_address,2768))
            if accepted!=meta['accepted'] or other!=accepted or actual!=after or unhooked!=actual:raise ValueError('Actual-main/ARM/unhooked transaction mismatch at '+str(meta['now']))
            traces.append(dict(metadata=meta,input_sha256=sha(before+optical),output_sha256=sha(after),stats=stats))
        time=batch[0][0]['now'];row=steps[time]
        if int(row['fuse_calls'])!=len(batch):raise ValueError('Incomplete selected batch')
        result=dict(time_ms=time,calls={k:int(row[k]) for k in ('predict_calls','external_calls','observe_calls','fuse_calls')},
                    measured_fusion_instruction_hooks=sum(t['stats']['instruction_hooks'] for t in traces),
                    maximum_isolated_stack=max(t['stats']['stack_bytes_including_arguments'] for t in traces),transactions=traces)
        results.append(result)
    report=dict(schema='g9.arm_navigation_workload.v1',hardware_tested=False,binary_sha256=core.manifest['binary_sha256'],
                capture=capture,selected_batches=results,maximum_selected_fusion_hooks=max((r['measured_fusion_instruction_hooks'] for r in results),default=0),
                source_sha256={p.name:sha(p.read_bytes()) for p in (Path(__file__),ROOT/'research/arm_core.py',ROOT/'sim/navigation_capture.py')},
                limitations=['Actual-main virtual call order; only the captured fuse methods execute on ARM.',
                    'Predictions, external-position work, geometry, control, peripherals and ISR entry/exit are not counted.',
                    'Selected batches favor logical work; they do not prove the largest instruction path over all records or inputs.',
                    'Instruction events are not measured cycles, WCET or a 1ms timing guarantee.'])
    a.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(dict(output=str(a.output),batches=len(results),maximum_fusion_hooks=report['maximum_selected_fusion_hooks'])))


if __name__=='__main__':main()
