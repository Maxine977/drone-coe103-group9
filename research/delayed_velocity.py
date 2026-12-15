"""Bounded interval-velocity candidate replay. Not deployed FlightCore navigation.

Synthetic examples assume a measured whole-observation delay and already-correct
world-axis average velocity. Optical height/yaw conversion is outside this study.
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


def native(mode,operations,*,epoch=0,position=0,velocity=0):
    if mode not in ('delay','point'):raise ValueError('Unknown delayed replay mode')
    exe=ROOT/'build/host'/('delayed_axis_native.exe' if sys.platform=='win32' else 'delayed_axis_native')
    text=f'{mode}\n{epoch} {position:.9g} {velocity:.9g}\n'+''.join(' '.join(str(v) if isinstance(v,str) else format(v,'.10g') for v in op)+'\n' for op in operations)
    result=subprocess.run([str(exe)],input=text,text=True,capture_output=True,check=True)
    rows=np.array([[float(v) for v in line.split()] for line in result.stdout.splitlines()])
    if rows.shape!=(len(operations),20) or not np.isfinite(rows).all():raise ValueError('Invalid delayed candidate output')
    report=json.loads(result.stderr);report['binary_sha256']=hashlib.sha256(exe.read_bytes()).hexdigest()
    return rows,report


def truth(t):
    t=np.asarray(t);v=.4*np.sin(3*t)+.15*np.sin(7*t)
    p=.4/3*(1-np.cos(3*t))+.15/7*(1-np.cos(7*t))
    return p,v


def scenario(delay_ms,*,seconds=20,window_ms=32,dropout=False,seed=103):
    if delay_ms not in range(0,201) or not 2<=window_ms<=50 or not 4<=seconds<=120:raise ValueError('Scenario outside candidate bounds')
    random=np.random.default_rng(seed);ops=[];times=[];indices=[];next_end=window_ms;bias=.04;variance=.0004
    for ms in range(8,round(seconds*1000)+1,8):
        now=ms*.001
        # Average acceleration over each known integration segment; add an
        # unmodelled bias for the estimator to identify from velocity evidence.
        a=float((truth(now)[1]-truth(now-.008)[1])/.008+bias)
        ops.append(('P',ms,a))
        while next_end+delay_ms<=ms:
            if not dropout or not 9<=next_end*.001<=11:
                average=float((truth(next_end*.001)[0]-truth((next_end-window_ms)*.001)[0])/(window_ms*.001))
                average+=float(random.normal(0,np.sqrt(variance)))
                ops.append(('O',next_end,window_ms,average,variance,5))
            next_end+=window_ms
        indices.append(len(ops)-1);times.append(now)
    outputs={};reports={};t=np.array(times);p,v=truth(t);warm=t>=2
    for mode in ('point','delay'):
        result,reports[mode]=native(mode,ops);outputs[mode]=result[indices]
    metrics={}
    for mode,out in outputs.items():
        metrics[mode]=dict(position_rmse_m=float(np.sqrt(np.mean((out[warm,8]-p[warm])**2))),
            velocity_rmse_mps=float(np.sqrt(np.mean((out[warm,9]-v[warm])**2))),final_bias=float(out[-1,10]),
            accepted=int(out[-1,3]),rejected_observations=int(out[-1,5]),maximum_replay_steps=int(out[-1,7]),
            covariance_min_eigenvalue=float(np.linalg.eigvalsh(out[:,11:].reshape(-1,3,3)).min()))
    report=dict(synthetic=True,delay_ms=delay_ms,window_ms=window_ms,dropout=dropout,seconds=seconds,seed=seed,
                metrics=metrics,native=reports,process_noise=dict(acceleration_psd=.002,bias_random_walk_psd=.0001),
                assumed_acceleration_bias=bias,velocity_variance=variance)
    trace=np.c_[t,p,v,outputs['point'][:,8:11],outputs['delay'][:,8:11],outputs['delay'][:,7]]
    return report,trace


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args(argv)
    a.output.mkdir(parents=True,exist_ok=True);cases=[]
    for name,delay,window,dropout in (('window-only',0,32,False),('72ms',72,32,False),('160ms-50ms-window',160,50,False),('72ms-dropout',72,32,True)):
        report,trace=scenario(delay,window_ms=window,dropout=dropout);report['name']=name;cases.append(report)
        with (a.output/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(('t','truth_p','truth_v','point_p','point_v','point_bias','delayed_p','delayed_v','delayed_bias','maximum_replay_steps'));w.writerows(trace)
    sources=('research/delayed_velocity.py','research/delayed_axis_native.cpp','work/自主飞行程序/User/Core/DelayedAxis.cpp','work/自主飞行程序/User/Core/DelayedAxis.hpp')
    report=dict(schema='g9.delayed_velocity.v1',candidate=True,deployed=False,cases=cases,
        source_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources},
        limits=['Single world-axis, chronological nonoverlapping velocity windows; not a general out-of-sequence smoother.',
                'Assumes known observation delay and already-correct world velocity average; no optical height/yaw/gyro conversion.',
                'Both compared methods use the same continuous Q; the point comparator is not unchanged FlightCore.',
                '40 retained acceleration segments; age <=200ms and width 2..50ms are necessary but do not guarantee coverage.',
                'Prediction gap >20ms or invalid acceleration invalidates the candidate until explicit reset.',
                'No external-position/range/barometer replay; no on-board activation or parameter-format change.',
                'Host timing excludes parse/output and is not STM32 WCET or a stack measurement.'])
    (a.output/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8');print(a.output/'report.json');return 0


if __name__=='__main__':raise SystemExit(main())
