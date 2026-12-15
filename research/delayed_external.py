"""Synthetic external-position/optical coexistence and scale-drift study."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from research.delayed_horizontal import ROOT,FIELDS,motion,scenario


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args(argv)
    a.output.mkdir(parents=True,exist_ok=True);reports=[];outputs={}
    cases=(('drift_without_reference',72,24,32,False,False),('drift_with_reference',72,24,32,True,False),
           ('dropout_with_reference',72,24,32,True,True),('long_delay_with_reference',160,48,50,True,False))
    for name,delay,gyro,width,external,dropout in cases:
        report,trace=scenario(delay,gyro,width,dropout=dropout,external=external,travel=True,flow_scale_error=.08)
        report['name']=name;reports.append(report);file=a.output/(name+'.csv')
        np.savetxt(file,trace,delimiter=',',header=','.join((*FIELDS,'truth_x','truth_y','truth_vx','truth_vy')),comments='')
        outputs[file.name]=hashlib.sha256(file.read_bytes()).hexdigest()
    sample=np.arange(40,12001,40)-24;truth=motion(sample*.001,travel=True)[3]
    measured=truth+np.c_[.015*np.sin(sample*.002),.012*np.cos(sample*.0017)]
    file=a.output/'synthetic_reference.csv'
    np.savetxt(file,np.c_[sample,sample+24,measured,truth,np.full(len(sample),.0004)],delimiter=',',
               header='sample_ms,arrival_ms,measured_x,measured_y,truth_x,truth_y,variance_m2',comments='')
    outputs[file.name]=hashlib.sha256(file.read_bytes()).hexdigest()
    files=('research/delayed_external.py','research/delayed_horizontal.py','research/delayed_horizontal_native.cpp',
           *(f'work/自主飞行程序/User/Core/{name}' for name in ('DelayedAxis.cpp','DelayedAxis.hpp','DelayedHorizontal.cpp',
             'DelayedHorizontal.hpp','Flow.cpp','Flow.hpp','FlowGeometry.cpp','FlowGeometry.hpp')))
    result=dict(schema='g9.delayed_external.v1',synthetic=True,deployable=False,cases=reports,outputs_sha256=outputs,
        sources_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in files},
        limitations=['Known image/gyro delays and oracle attitude/height; not actual-main or physical flight evidence.',
                     'Synthetic 25Hz independent position, 24ms latency and deterministic sinusoidal error; not measured camera/UWB noise.',
                     'Configured optical scale is 8% high; no parameter fitting or recommendation to deploy these settings.',
                     'Only horizontal position is handled by this candidate; vertical fusion and actual-main transaction remain separate.',
                     'Accepted position gates are latched; known observations replay without revising their admission decision.',
                     'Positions older than the committed optical horizon or a full eight-point queue are rejected explicitly.'])
    (a.output/'report.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print(json.dumps([{'name':r['name'],'metrics':r['metrics'],'native':r['native'],'counters':r['counters']} for r in reports],indent=2));return 0


if __name__=='__main__':raise SystemExit(main())
