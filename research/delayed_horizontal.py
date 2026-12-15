"""Synthetic raw-optical replay of the C++ delayed horizontal candidate.

Analytic height, yaw and acceleration are oracle inputs. Independent quadrature
generates integer counts with separate image and gyro delays. No hardware,
attitude estimator, full perspective camera or actual-main integration is claimed.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
FIELDS=('time_ms','flow_result','baseline_accepted','x','y','vx','vy','bx','by',
        'baseline_x','baseline_y','baseline_vx','baseline_vy','measured_vx','measured_vy',
        'model_bound','variance','accepted_count','geometry_rejected','optical_rejected',
        'innovation_rejected','baseline_accepted_count','baseline_rejected','gyro_rejected','maximum_replay_steps')


def native(mode,commands,*,build_dir=None):
    exe=(Path(build_dir).resolve() if build_dir is not None else ROOT/'build/host')/('delayed_horizontal_native.exe' if sys.platform=='win32' else 'delayed_horizontal_native')
    run=subprocess.run([str(exe)],input=mode+'\n'+'\n'.join(commands)+'\n',text=True,capture_output=True,check=True)
    rows=np.array([[float(v) for v in line.split()] for line in run.stdout.splitlines()])
    if not np.isfinite(rows).all():raise ValueError('Nonfinite native result')
    report=json.loads(run.stderr);report['native_sha256']=hashlib.sha256(exe.read_bytes()).hexdigest()
    return rows,report


def motion(t,*,travel=False):
    t=np.asarray(t)
    height=.55+.16*np.sin(2.7*t);yaw=2.9+.65*np.sin(1.8*t)
    velocity=np.stack((.5*np.sin(2.4*t)+.12*np.sin(5*t),.4*np.sin(1.6*t)),axis=-1)
    position=np.stack((.5/2.4*(1-np.cos(2.4*t))+.12/5*(1-np.cos(5*t)),.4/1.6*(1-np.cos(1.6*t))),axis=-1)
    if travel:
        velocity[...,0]+=.2*(1-np.exp(-t));position[...,0]+=.2*(t+np.exp(-t)-1)
    gyro=np.stack((.25*np.sin(3.2*t),.3*np.cos(2.3*t)),axis=-1)
    return height,yaw,velocity,position,gyro


def scenario(image_delay_ms=72,gyro_delay_ms=24,window_ms=32,seconds=12,dropout=False,*,build_dir=None,
             external=False,travel=False,flow_scale_error=0,position_lag_ms=0,external_latency_ms=24,
             external_after_flow=False,external_stop_ms=None,flush_ms=0):
    if not 0<=image_delay_ms<=200 or not 0<=gyro_delay_ms<=80 or not 2<=window_ms<=50 or window_ms%2 or not 4<=seconds<=60:
        raise ValueError('Scenario outside supported bounds')
    scale=.002131944;rotation=1.526887;acceleration_bound=2.;bias=np.array([.04,-.03])
    if not np.isfinite(flow_scale_error) or abs(flow_scale_error)>.2:raise ValueError('Scale error outside study bounds')
    if not 0<=position_lag_ms<=100 or not 0<=external_latency_ms<=100 or not 0<=flush_ms<=400 or flush_ms%2:
        raise ValueError('Horizon study outside bounds')
    trajectory=lambda t:motion(t,travel=travel)
    times=np.arange(320,int(seconds*1000)+1,window_ms,dtype=int)
    duration=window_ms*.001;nodes,weights=np.polynomial.legendre.leggauss(12)
    def interval(delay):return times[:,None]*.001-delay*.001-duration*.5+nodes[None,:]*duration*.5
    height,yaw,velocity,_,_=trajectory(interval(image_delay_ms));gyro=trajectory(interval(gyro_delay_ms))[-1]
    c,s=np.cos(yaw),np.sin(yaw)
    body=np.stack((c*velocity[...,0]+s*velocity[...,1],-s*velocity[...,0]+c*velocity[...,1]),axis=-1)
    angular=body/height[...,None]+rotation*np.stack((gyro[...,1],-gyro[...,0]),axis=-1)
    increments=-np.sum(angular*weights[None,:,None],axis=1)*(duration*.5)/scale
    # Retain sub-count image motion across contiguous windows to avoid a false DC bias.
    total=np.rint(np.cumsum(increments,axis=0));counts=np.diff(np.vstack((np.zeros(2),total)),axis=0).astype(int)
    optical={int(t):pair for t,pair in zip(times,counts)}
    final_time=int(seconds*1000)+flush_ms
    prediction=set(range(8,final_time+1,8))|set(times)
    operations=[];last_predict=0
    for stamp in range(0,final_time+1,2):
        h,y,v,_,g=trajectory(stamp*.001);operations.append(f'G {stamp} {g[0]:.10g} {g[1]:.10g}')
        if stamp in prediction:
            acceleration=(v-trajectory(last_predict*.001)[2])/((stamp-last_predict)*.001)+bias
            operations.append(f'P {stamp} {acceleration[0]:.10g} {acceleration[1]:.10g} {h:.10g} {y:.10g}');last_predict=stamp
        external_line=None
        if external and max(40,external_latency_ms+8)<=stamp<=seconds*1000 and stamp%40==0 and (external_stop_ms is None or stamp<external_stop_ms):
            sample=stamp-external_latency_ms;reference=trajectory(sample*.001)[3]
            reference=reference+np.array([.015*np.sin(sample*.002),.012*np.cos(sample*.0017)])
            external_line=f'E {sample} {reference[0]:.10g} {reference[1]:.10g} .0004'
            if not external_after_flow:operations.append(external_line)
        if stamp in optical:
            dx,dy=optical[stamp];quality=0 if dropout and 5000<=stamp<6200 else 100
            operations.append(f'O {stamp} {window_ms} {dx} {dy} {quality}')
        if external_line is not None and external_after_flow:operations.append(external_line)
    header=f'{image_delay_ms} {gyro_delay_ms} {scale*(1+flow_scale_error)} {rotation} {acceleration_bound}'
    mode=('horizon\n'+header+f' {position_lag_ms}') if position_lag_ms else 'pipeline\n'+header
    output,native_report=native(mode,operations,build_dir=build_dir)
    if output.shape!=(len(times),len(FIELDS)):raise ValueError('Unexpected replay shape')
    _,_,truth_v,truth_p,_=trajectory(times*.001);warm=times>=2000
    metrics={}
    for name,p,v in [('candidate',output[:,3:5],output[:,5:7]),('current_geometry_lpf_point',output[:,9:11],output[:,11:13])]:
        metrics[name]=dict(position_rmse_m=float(np.sqrt(np.mean(np.sum((p-truth_p)[warm]**2,axis=1)))),
                           velocity_rmse_mps=float(np.sqrt(np.mean(np.sum((v-truth_v)[warm]**2,axis=1)))),
                           final_position_error_m=float(np.linalg.norm((p-truth_p)[-1])))
    report=dict(synthetic=True,image_delay_ms=image_delay_ms,gyro_alignment_ms=gyro_delay_ms,window_ms=window_ms,
        dropout=dropout,seconds=seconds,world_acceleration_bound=acceleration_bound,metrics=metrics,native=native_report,
        external_position=external,travel=travel,flow_scale_error=flow_scale_error,
        position_lag_ms=position_lag_ms,external_latency_ms=external_latency_ms,external_after_flow=external_after_flow,
        external_stop_ms=external_stop_ms,flush_ms=flush_ms,
        counters=dict(zip(FIELDS[17:],map(int,output[-1,17:]))),maximum_model_bound_mps=float(output[:,15].max()))
    return report,np.c_[output,truth_p,truth_v]


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args(argv)
    a.output.mkdir(parents=True,exist_ok=True);reports=[]
    for name,delay,gyro,width,drop in [('short',0,24,8,False),('delayed',72,24,32,False),
                                    ('long',160,48,50,False),('dropout',72,24,32,True)]:
        report,trace=scenario(delay,gyro,width,dropout=drop);report['name']=name;reports.append(report)
        np.savetxt(a.output/(name+'.csv'),trace,delimiter=',',header=','.join((*FIELDS,'truth_x','truth_y','truth_vx','truth_vy')),comments='')
    files=['research/delayed_horizontal.py','research/delayed_horizontal_native.cpp']
    files.extend('work/自主飞行程序/User/Core/'+f for f in ('DelayedAxis.cpp','DelayedAxis.hpp','DelayedHorizontal.cpp','DelayedHorizontal.hpp','FlowGeometry.cpp','FlowGeometry.hpp','Flow.cpp','Flow.hpp'))
    report=dict(schema='g9.delayed_horizontal.v1',synthetic=True,deployable=False,cases=reports,
        source_sha256={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files},
        limitations=['Oracle height/yaw and known independent image/gyro delays; no actual-main integration.',
                     'Candidate and comparator use continuous Q and count-quantization inflation; comparator is not the unchanged deployed Navigation.',
                     'Planar small-tilt model omits yaw-image rotation, full perspective and terrain.',
                     'Geometry covariance error bound excludes sensor/interpolation error; adding its square to R is a heuristic.',
                     'Integer counts assume cumulative retained fractional displacement; 1/6 endpoint noise inflation neglects inter-window correlation.',
                     'No external absolute-position updates, physical axis validation, MCU WCET or flight evidence.'])
    (a.output/'report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print(json.dumps({'output':str(a.output),'cases':[{k:r[k] for k in ('name','metrics','counters')} for r in reports]},indent=2));return 0


if __name__=='__main__':raise SystemExit(main())
