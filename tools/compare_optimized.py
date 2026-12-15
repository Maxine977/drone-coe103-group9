"""Compare debug and optimized host executions of identical optical scenarios.

This checks compiler-sensitive numeric behavior, not ARM instructions or WCET.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))
from research.delayed_horizontal import scenario


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference',type=Path,default=ROOT/'build/host')
    parser.add_argument('--optimized',type=Path,default=ROOT/'build/host-lto')
    parser.add_argument('--output',type=Path,default=ROOT/'build/optimized-comparison.json')
    args=parser.parse_args(argv);cases=[]
    for delay,gyro,width,dropout,external,lag in ((0,24,8,False,False,0),(72,24,32,False,False,0),(160,48,50,False,False,0),
              (72,24,32,True,False,0),(72,24,32,False,True,0),(160,48,50,False,True,0),
              (0,24,8,False,True,100),(72,24,32,True,True,100)):
        options=dict(dropout=dropout,external=external,travel=external,flow_scale_error=.08 if external else 0,
            position_lag_ms=lag,external_latency_ms=100 if lag else 24,external_after_flow=bool(lag),flush_ms=160 if lag else 0)
        reference,a=scenario(delay,gyro,width,build_dir=args.reference,**options)
        optimized,b=scenario(delay,gyro,width,build_dir=args.optimized,**options)
        np.testing.assert_array_equal(a[:,[0,1,2,*range(17,25)]],b[:,[0,1,2,*range(17,25)]])
        np.testing.assert_allclose(a,b,rtol=2e-5,atol=2e-6)
        for field in reference['native']:
            if field=='native_sha256':continue
            if reference['native'][field]!=optimized['native'][field]:raise ValueError('Optimized external gate mismatch')
        cases.append(dict(image_delay_ms=delay,gyro_alignment_ms=gyro,window_ms=width,dropout=dropout,external=external,position_lag_ms=lag,
            rows=len(a),maximum_absolute_difference=float(np.abs(a-b).max()),
            reference_native=reference['native'],optimized_native=optimized['native']))
    report=dict(schema='g9.optimized_host_comparison.v1',hardware_tested=False,cases=cases,
        limitation='GCC host optimization equivalence; not AC6 execution equivalence or target timing evidence.')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps({'output':str(args.output),'rows':sum(c['rows'] for c in cases),
                      'maximum_absolute_difference':max(c['maximum_absolute_difference'] for c in cases)}));return 0


if __name__=='__main__':raise SystemExit(main())
