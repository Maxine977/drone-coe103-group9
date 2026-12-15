"""Synthetic common-horizon admission, late position and disconnect study."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from research.delayed_horizontal import ROOT,FIELDS,scenario

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args(argv)
    a.output.mkdir(parents=True,exist_ok=True);reports=[];outputs={}
    cases=(('immediate_late_position',0,8,0,True,None),('reserved_late_position',0,8,100,True,None),
           ('external_disconnect',0,8,100,True,6000),('external_absent',0,8,100,False,None),
           ('long_image_delay',160,50,100,True,None))
    for name,delay,width,lag,external,stop in cases:
        report,trace=scenario(delay,24,width,external=external,travel=True,flow_scale_error=.08,
            position_lag_ms=lag,external_latency_ms=100,external_after_flow=True,external_stop_ms=stop,flush_ms=400)
        report['name']=name;reports.append(report);file=a.output/(name+'.csv')
        np.savetxt(file,trace,delimiter=',',header=','.join((*FIELDS,'truth_x','truth_y','truth_vx','truth_vy')),comments='')
        outputs[file.name]=hashlib.sha256(file.read_bytes()).hexdigest()
    files=('research/fusion_horizon.py','research/delayed_horizontal.py','research/delayed_horizontal_native.cpp',
           *(f'work/自主飞行程序/User/Core/{name}' for name in ('DelayedAxis.cpp','DelayedAxis.hpp','DelayedHorizontal.cpp',
             'DelayedHorizontal.hpp','Flow.cpp','Flow.hpp','FlowGeometry.cpp','FlowGeometry.hpp')))
    report=dict(schema='g9.fusion_horizon.v1',synthetic=True,deployable=False,cases=reports,outputs_sha256=outputs,
        sources_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in files},
        flow_result=dict(rejected=0,fused=1,queued=2),
        limitations=['Oracle attitude/height, known image/gyro delays, synthetic 25Hz position with 100ms latency.',
                     'Admission into the optical queue is not fusion success; final native counters include a 400ms input-free prediction tail.',
                     'At 125Hz, reservation consumes about 13 of 16 slots; higher input rates remain bounded but may reject.',
                     'Freshness uses original optical read time; draining old measurements cannot refresh health.',
                     'No actual-main integration, physical radio/axis validation, measured stack or MCU timing evidence.'])
    (a.output/'report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print(json.dumps([{'name':r['name'],'metrics':r['metrics']['candidate'],'native':r['native']} for r in reports],indent=2));return 0

if __name__=='__main__':raise SystemExit(main())
