"""Compare retained-input replay work and numerical results across two builds.

Core timing excludes parsing/printing but remains host-only, not STM32 WCET.
The baseline is an explicitly preserved earlier build, never guessed from a date.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import statistics
import subprocess
import sys
import numpy as np


def workloads():
    segments=[f'P {t} {.15*np.sin(t*.07):.10g}' for t in range(20,801,20)]
    positions=[f'E {t} 0 .01 100' for t in (703,717,729,741,753,767,779,793)]
    yield 'forty_inputs_eight_positions','0 0 0',segments+positions+['O 797 50 0 .0025 100']
    yield 'forty_inputs_no_positions','0 0 0',segments+['O 600 50 0 .0025 100']
    stream=[]
    for t in range(8,8001,8):
        a=-.125*np.sin((t-4)*.0005);stream.append(f'P {t} {a:.10g}')
        if t>=48 and t%40==8:
            stamp=t-25;value=.5*np.sin(stamp*.0005)
            stream.append(f'E {stamp} {value:.10g} .0025 5')
        if t>=88:
            end=t-72;velocity=(.5*np.sin(end*.0005)-.5*np.sin((end-8)*.0005))/.008
            stream.append(f'O {end} 8 {velocity:.10g} .001 5')
    yield 'eight_seconds_flow_and_position','0 0 .25',stream


def run(exe,payload):
    r=subprocess.run([str(exe.resolve())],input=payload,text=True,capture_output=True,check=True)
    rows=np.fromstring(r.stdout,sep=' ').reshape(-1,25)
    return rows,json.loads(r.stderr)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline-build',type=Path,required=True)
    p.add_argument('--build',type=Path,default=Path('build/host-lto'))
    p.add_argument('--output',type=Path,default=Path('build/replay-work'))
    p.add_argument('--repeats',type=int,default=5);a=p.parse_args(argv)
    if not 1<=a.repeats<=20:p.error('repeats must be 1..20')
    suffix='.exe' if sys.platform=='win32' else ''
    executables=[root/('delayed_axis_native'+suffix) for root in (a.baseline_build,a.build)]
    a.output.mkdir(parents=True,exist_ok=True);cases=[]
    for name,initial,commands in workloads():
        payload='external\n'+initial+'\n'+'\n'.join(commands)+'\n'
        (a.output/(name+'.txt')).write_text(payload,encoding='utf-8')
        timings=[[],[]];arrays=[]
        for index,exe in enumerate(executables):
            run(exe,payload) # warm process/code path; no statistic from this run
            rows=None
            for _ in range(a.repeats):
                current,metadata=run(exe,payload)
                if rows is not None:np.testing.assert_array_equal(current,rows)
                rows=current;timings[index].append(metadata['host_core_total_ns'])
            arrays.append(rows)
        before,after=arrays
        np.testing.assert_array_equal(before[:,[0,1,2,3,4,5,20,21,22,23,24]],after[:,[0,1,2,3,4,5,20,21,22,23,24]])
        np.testing.assert_allclose(before[:,8:20],after[:,8:20],atol=4e-6,rtol=8e-5)
        if not after[:,0].all() or after[:,7].max()>11:raise ValueError('Unexpected rejection or work-bound violation')
        np.savetxt(a.output/(name+'-before.csv'),before,delimiter=',')
        np.savetxt(a.output/(name+'-after.csv'),after,delimiter=',')
        cases.append(dict(name=name,operations=len(after),maximum_covariance_propagations=[int(v[:,7].max()) for v in arrays],
            summed_covariance_propagations=[int(v[:,6].sum()) for v in arrays],
            maximum_state_covariance_difference=float(np.max(np.abs(before[:,8:20]-after[:,8:20]))),
            host_core_ns_samples=timings,host_core_ns_median=[statistics.median(v) for v in timings],
            input_sha256=hashlib.sha256(payload.encode()).hexdigest()))
    report=dict(schema='g9.replay_work.v1',hardware_tested=False,cases=cases,
        executables=[dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in executables],
        limitation='Counts cover covariance propagations, not input scans, geometry, all ISR work or target cycles. Host timing is not STM32 WCET.')
    (a.output/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2));return 0

if __name__=='__main__':raise SystemExit(main())
