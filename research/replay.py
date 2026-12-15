"""Replay one identical IMU capture through original C, C++ reproduction,
improved complementary attitude and a host-only MEKF candidate.

Outputs per-sample CSV and machine-readable error/cost evidence. Host runtimes
include timer/Python overhead and are not STM32 WCET or flight validation.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import platform
import subprocess
import sys
import time
import numpy as np
from .attitude_ekf import AttitudeEkf,from_euler

ROOT=Path(__file__).resolve().parents[1]
NAMES=('original_c','faithful_cpp','improved_complementary','mekf_candidate')
FIELDS=('ax_g','ay_g','az_g','gx_rad_s','gy_rad_s','gz_rad_s')

def angular_error(estimate,reference):return (estimate-reference+180)%360-180

def orientation_errors(estimate,reference):
    valid=np.isfinite(estimate).all(axis=1)&np.isfinite(reference).all(axis=1)
    if not valid.any():return dict(valid_samples=0,invalid_samples=len(estimate),rmse_deg=None,p95_deg=None,maximum_deg=None)
    errors=[]
    for e,r in zip(estimate[valid],reference[valid]):
        qe,qr=from_euler(*np.deg2rad(e)),from_euler(*np.deg2rad(r))
        errors.append(math.degrees(2*math.acos(np.clip(abs(qe@qr),0,1))))
    errors=np.array(errors)
    return dict(valid_samples=int(valid.sum()),invalid_samples=int((~valid).sum()),rmse_deg=float(np.sqrt(np.mean(errors**2))),
                p95_deg=float(np.quantile(errors,.95,method='higher')),maximum_deg=float(np.max(errors)),
                axis_rmse_deg=np.sqrt(np.mean(angular_error(estimate[valid],reference[valid])**2,axis=0)).tolist())

def lag(t,estimate,reference):
    """Correlation lag on a declared uniform interpolation grid; positive is lag."""
    result=[];period=float(np.median(np.diff(t)))
    grid=np.arange(t[0],t[-1],period)
    for axis in range(3):
        e=np.rad2deg(np.unwrap(np.deg2rad(estimate[:,axis])));r=np.rad2deg(np.unwrap(np.deg2rad(reference[:,axis])))
        if not np.isfinite(e).all() or np.std(r)<1 or len(grid)<50:result.append(None);continue
        e=np.interp(grid,t,e);r=np.interp(grid,t,r);best=(-2,0)
        for shift in range(-min(25,int(.2/period)),min(25,int(.2/period))+1):
            a=e[shift:] if shift>0 else e[:shift] if shift<0 else e
            b=r[:-shift] if shift>0 else r[-shift:] if shift<0 else r
            score=float(np.corrcoef(a,b)[0,1]) if np.std(a)>1e-10 and np.std(b)>1e-10 else -2
            if score>best[0]:best=(score,shift*period)
        result.append(dict(seconds=best[1],correlation=best[0]) if best[0]>.5 else None)
    return result

def compare(samples,t,reference=None):
    samples=np.asarray(samples,dtype=float);t=np.asarray(t,dtype=float)
    if samples.ndim!=2 or samples.shape[1]!=6 or not 2<=len(samples)<=200000 or len(t)!=len(samples) or not np.isfinite(samples).all() or not np.isfinite(t).all():
        raise ValueError('Expected 2..200000 finite six-axis IMU samples and timestamps')
    dt=np.diff(t)
    if np.any(dt<=0) or np.max(dt)>.02 or np.min(dt)<.0005:raise ValueError('Replay requires 0.5..20 ms steps; low-rate GUI data is insufficient')
    if not .5<np.linalg.norm(samples[0,:3])<1.5:raise ValueError('Start capture with a valid stationary gravity reference')
    dt=np.r_[dt[0],dt] # explicit convention: first row advances by the first measured interval
    executable=ROOT/'build/host'/('replay_native.exe' if sys.platform=='win32' else 'replay_native')
    if not executable.exists():raise RuntimeError('Build CMake host targets before replay')
    text=''.join(' '.join(format(float(v),'.10g') for v in row)+'\n' for row in np.c_[samples,dt])
    process=subprocess.run([str(executable)],input=text,text=True,capture_output=True,check=True)
    native=np.array([[float(v) for v in line.split()] for line in process.stdout.splitlines()])
    if native.shape!=(len(t),11):raise ValueError('Native replay output shape mismatch')
    timing=json.loads(process.stderr);ekf=AttitudeEkf(samples[0,:3]);candidate=[];duration=0
    for row,step in zip(samples,dt):
        before=time.perf_counter_ns();candidate.append(np.rad2deg(ekf.update(row[:3],row[3:],step)));duration+=time.perf_counter_ns()-before
    output={NAMES[i]:native[:,i*3:i*3+3] for i in range(3)};output[NAMES[3]]=np.array(candidate)
    same=angular_error(output['original_c'],output['faithful_cpp'])
    valid=np.isfinite(same).all(axis=1)
    report=dict(schema='g9.replay.v1',samples=len(t),duration_s=float(t[-1]-t[0]),hardware_tested=False,
        initial_yaw='zero for every six-axis method; reference yaw rebased to first row',
        first_step_s=float(dt[0]),reproduction_max_abs_deg=float(np.max(np.abs(same[valid]))) if valid.any() else None,
        reproduction_invalid_samples=int((~valid).sum()),host_timing=timing,
        mekf_host_total_ns=duration,mekf_state_array_bytes=ekf.q.nbytes+ekf.bias.nbytes+ekf.P.nbytes,
        mekf_accepted_acceleration=ekf.accepted,mekf_rejected_acceleration=ekf.rejected,mekf_rejected_gyro=ekf.rejected_gyro,
        environment=dict(python=sys.version,platform=platform.platform(),numpy=np.__version__,native_build='CMake host build; inspect build/host/CMakeCache.txt'),
        timing_limitation='C++ timers and Python/NumPy overhead differ; these are host diagnostics, not board WCET or a fair language benchmark')
    if reference is not None:
        reference=np.array(reference,dtype=float,copy=True)
        if reference.shape!=(len(t),3) or not np.isfinite(reference).all():raise ValueError('Reference attitude must match every input row')
        reference[:,2]=angular_error(reference[:,2],reference[0,2])
        report['errors']={name:dict(**orientation_errors(value,reference),lag=lag(t,value,reference)) for name,value in output.items()}
    else:report['errors']=None
    return output,report,native[:,10]

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('input',type=Path);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--reference-metadata',type=Path);args=parser.parse_args(argv)
    with args.input.open(newline='',encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    t=np.array([float(r['t']) for r in rows]);samples=np.array([[float(r[k]) for k in FIELDS] for r in rows])
    ref_fields=('ref_roll_deg','ref_pitch_deg','ref_yaw_deg')
    reference=np.array([[float(r[k]) for k in ref_fields] for r in rows]) if rows and all(k in rows[0] for k in ref_fields) else None
    output,report,weights=compare(samples,t,reference)
    report['input_sha256']=hashlib.sha256(args.input.read_bytes()).hexdigest()
    report['reference_metadata']=json.loads(args.reference_metadata.read_text(encoding='utf-8-sig')) if args.reference_metadata else {'kind':'unspecified; diagnostic only'}
    source_paths=[ROOT/'research/attitude_ekf.py',ROOT/'research/replay_native.cpp',ROOT/'work/自主飞行程序/User/Core/Baseline.cpp',
                  ROOT/'work/自主飞行程序/User/Core/Estimation.cpp',ROOT/'work/四轴飞行器程序-V1.0/User/IMU.c']
    report['source_sha256']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'report.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    with (args.output/'estimates.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['t',*(f'{name}_{axis}_deg' for name in NAMES for axis in ('roll','pitch','yaw')),'improved_acceleration_weight'])
        for i,time_ in enumerate(t):writer.writerow([time_,*(float(v) if math.isfinite(v) else '' for name in NAMES for v in output[name][i]),weights[i]])
    print(args.output/'report.json');return 0

if __name__=='__main__':raise SystemExit(main())
