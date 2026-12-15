"""Synthetic optical timing/coordinate audit, not a delayed-state estimator.

Integrates ideal image angular motion over a known delayed window. All height,
yaw and velocity are analytic oracle inputs; no hardware delay is identified.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
METHODS=('current_geometry_raw','previous_body_filter','current_world_filter','midpoint_geometry_raw','midpoint_world_filter')
CASES=(('constant',0,.008),('turning',0,.008),('height',48,.032),('acceleration',48,.008),('combined',80,.05))


def motion(kind,t):
    t=np.asarray(t);h=np.full(t.shape,.477);yaw=np.zeros(t.shape)
    velocity=np.stack((np.full(t.shape,.35),np.full(t.shape,.1)),axis=-1)
    if kind=='turning':
        h=np.full(t.shape,.25);yaw=2*t;velocity[...,0]=.6;velocity[...,1]=.2
    if kind in ('height','combined'):h=.55+.2*np.sin(3*t)
    if kind in ('acceleration','combined'):
        velocity=np.stack((.4*np.sin(4*t),.3*np.cos(3*t)),axis=-1)
    if kind=='combined':yaw=.65*np.sin(2*t)
    return h,yaw,velocity


def norm_metrics(error):
    norm=np.linalg.norm(error,axis=1)
    return dict(rms=float(np.sqrt(np.mean(norm**2))),p95=float(np.quantile(norm,.95)),maximum=float(np.max(norm)))


def run_case(kind,delay_ms,interval,*,seconds=8,scale=.002131944,cutoff=8):
    if kind not in {c[0] for c in CASES} or not 0<=delay_ms<=80 or not .002<=interval<=.05 or not 3<=seconds<=60 or not .0001<=scale<=.01 or not 0<=cutoff<=30:
        raise ValueError('Timing scenario outside supported bounds')
    t=np.arange(.2,seconds,interval);mid=t-delay_ms*.001-interval*.5
    # Eight-point Gauss-Legendre integration of R(-yaw(t))*v_world(t)/h(t).
    # This forward observation law is independent of FlowVelocity conversion.
    nodes,weights=np.polynomial.legendre.leggauss(8)
    sample=mid[:,None]+nodes[None,:]*(interval*.5)
    h,yaw,velocity=motion(kind,sample);c,s=np.cos(yaw),np.sin(yaw)
    body=np.stack((c*velocity[...,0]+s*velocity[...,1],-s*velocity[...,0]+c*velocity[...,1]),axis=-1)
    increments=-np.sum(body/h[...,None]*weights[None,:,None],axis=1)*(interval*.5)/scale
    # Retain subcount image displacement across reads, as in the rigid-body
    # model, rather than rounding each burst into a spurious constant DC bias.
    cumulative=np.rint(np.cumsum(increments,axis=0))
    counts=np.diff(np.vstack((np.zeros(2),cumulative)),axis=0).astype(int)
    height,heading,truth=motion(kind,t);hm,ym,truth_mid=motion(kind,mid)
    inputs=np.c_[np.full(len(t),interval),counts,height,heading,hm,ym]
    exe=ROOT/'build/host'/('flow_timing_native.exe' if sys.platform=='win32' else 'flow_timing_native')
    wire=f'{scale:.10g} {cutoff:.10g}\n'+''.join(' '.join(format(float(v),'.10g') for v in row)+'\n' for row in inputs)
    run=subprocess.run([str(exe)],input=wire,text=True,capture_output=True,check=True)
    output=np.array([[float(v) for v in line.split()] for line in run.stdout.splitlines()])
    if output.shape!=(len(t),10) or not np.isfinite(output).all():raise ValueError('Invalid native optical timing output')
    warm=t>=1.5;metrics={}
    for i,name in enumerate(METHODS):
        v=output[:,i*2:i*2+2]
        metrics[name]=dict(current_velocity=norm_metrics((v-truth)[warm]),midpoint_velocity=norm_metrics((v-truth_mid)[warm]))
    report=dict(synthetic=True,scenario=kind,delay_ms=delay_ms,window_s=interval,scale=scale,cutoff_hz=cutoff,
                rows=len(t),evaluated_rows=int(warm.sum()),metrics=metrics,native=json.loads(run.stderr),
                native_sha256=hashlib.sha256(exe.read_bytes()).hexdigest())
    trace=np.c_[t,mid,counts,height,heading,hm,ym,truth,truth_mid,output]
    return report,trace


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args(argv)
    a.output.mkdir(parents=True,exist_ok=True);reports=[]
    fields=('t','midpoint_t','dx','dy','current_height','current_yaw','midpoint_height','midpoint_yaw',
            'truth_vx','truth_vy','midpoint_vx','midpoint_vy',*(f'{method}_{axis}' for method in METHODS for axis in ('vx','vy')))
    for kind,delay,interval in CASES:
        report,trace=run_case(kind,delay,interval);reports.append(report)
        with (a.output/(kind+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(fields);w.writerows(trace)
    sources=('research/flow_timing.py','research/flow_timing_native.cpp','work/自主飞行程序/User/Core/Flow.cpp')
    report=dict(schema='g9.flow_timing.v1',synthetic=True,cases=reports,
        source_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources},
        limitations=['Perfect analytic height/yaw and ground motion, no attitude/navigation estimation or hardware timing.',
                     'Midpoint geometry is an oracle diagnostic; not on-board history or delay compensation.',
                     'Assumed whole-image delay is not proven equal to parameter 18 gyro alignment.',
                     'No full perspective, yaw-image-rotation, terrain or rolling-exposure model.',
                     'Quantization assumes a cumulative integer image counter with retained subcount motion.',
                     'World-frame filtering removes basis mixing; temporal low-pass lag and delayed velocity remain.'])
    (a.output/'report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print(a.output/'report.json');return 0


if __name__=='__main__':raise SystemExit(main())
