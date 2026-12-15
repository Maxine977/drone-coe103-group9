"""Same-input navigation replay with optional magnetic observations and reference.

Runs authoritative C++ estimation/flow code, plus a labelled host fixed-gain
candidate. This event replay does not reproduce board interrupt phases. Optional
observations appear only on new-sample rows; absence is not a zero measurement.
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
import numpy as np
from .replay import orientation_errors

ROOT=Path(__file__).resolve().parents[1]
IMU=('t','ax_g','ay_g','az_g','gx_rad_s','gy_rad_s','gz_rad_s')
GROUPS={
    'range':('range_t','range_m'),
    'baro':('baro_t','baro_height_m'),
    'flow':('flow_t','dx','dy','quality','observation','motion','shutter','flow_dt'),
    'mag':('mag_t','mx','my','mz'),
    'external':('external_t','external_x','external_y','external_h','external_variance'),
}
FIELDS=(*IMU,*(f for group in GROUPS.values() for f in group))
NAMES=('flight_six_axis','flight_magnetic','fixed_gain_candidate')
STATE=('x','y','h','vx','vy','climb','roll','pitch','yaw','horizontal_valid','vertical_valid','bias_x','bias_y','bias_h')

def encode_rows(rows):
    if not 2<=len(rows)<=200000:raise ValueError('Expected 2..200000 replay rows')
    t=np.array([float(row['t']) for row in rows]);dt=np.diff(t)
    if not np.isfinite(t).all() or t[0]<0 or t[-1]>=4294967 or np.any(dt<.000999) or np.any(dt>.020001):
        raise ValueError('Replay requires monotonic 1..20ms IMU samples on a nonnegative clock')
    if np.any(np.abs(t*1000-np.rint(t*1000))>1e-5):raise ValueError('Firmware timestamps use whole milliseconds')
    encoded=[];counts={key:0 for key in GROUPS}
    for i,row in enumerate(rows):
        imu=[float(row[k]) for k in IMU[1:]]
        if not all(math.isfinite(v) for v in imu):raise ValueError('Nonfinite IMU input')
        if i==0 and not .5<np.linalg.norm(imu[:3])<1.5:raise ValueError('Start with stationary gravity reference')
        values=[round(t[i]*1000),dt[max(0,i-1)],*imu]
        for name,fields in GROUPS.items():
            present=[row.get(k) not in (None,'') for k in fields]
            if any(present) and not all(present):raise ValueError(f'Incomplete {name} observation')
            if not any(present):values.extend([0]*(len(fields)+1));continue
            v=[float(row[k]) for k in fields]
            if not all(math.isfinite(x) for x in v) or not 0<=v[0]<4294967 or abs(v[0]*1000-round(v[0]*1000))>1e-5:raise ValueError(f'Invalid {name} sample')
            v[0]=round(v[0]*1000)
            if name=='flow':
                for index,lo,hi in ((1,-32768,32767),(2,-32768,32767),(3,0,255),(4,0,255),(5,0,255),(6,0,0xffffff)):
                    if v[index]!=int(v[index]) or not lo<=v[index]<=hi:raise ValueError('Flow counts/status outside wire range')
            counts[name]+=1;values.extend([1,*v])
        encoded.append(values)
    return t,np.array(encoded),counts

def compare(rows,*,scale=.002131944,rotation=1.526887,cutoff=8.,delay_ms=48,mag_reference=50.,declination=0.):
    config=(scale,rotation,cutoff,delay_ms,mag_reference,declination)
    if not all(math.isfinite(v) for v in config) or not .0001<=scale<=.01 or abs(rotation)>3 or not 0<=cutoff<=30 or \
       delay_ms!=int(delay_ms) or not 0<=delay_ms<=80 or delay_ms%8 or not 5<=mag_reference<=20000 or abs(declination)>math.pi:raise ValueError('Replay configuration outside firmware bounds')
    config=(scale,rotation,cutoff,int(delay_ms),mag_reference,declination)
    t,encoded,counts=encode_rows(rows)
    path=ROOT/'build/host'/('fusion_native.exe' if sys.platform=='win32' else 'fusion_native')
    text=' '.join(str(v) for v in config)+'\n'+''.join(' '.join(format(float(v),'.10g') for v in row)+'\n' for row in encoded)
    result=subprocess.run([str(path)],input=text,text=True,capture_output=True,check=True)
    native=np.array([[float(v) for v in line.split()] for line in result.stdout.splitlines()])
    if native.shape!=(len(rows),37) or not np.isfinite(native).all():raise ValueError('Invalid native fusion output')
    outputs={NAMES[0]:native[:,:14],NAMES[1]:native[:,14:28],NAMES[2]:native[:,28:36]}
    report=dict(schema='g9.fusion_replay.v1',samples=len(rows),duration_s=float(t[-1]-t[0]),observations=counts,
        configuration=dict(zip(('scale','rotation','cutoff_hz','delay_ms','mag_reference','declination_rad'),config)),
        first_step_s=float(encoded[0,1]),native=json.loads(result.stderr),magnetic_accepted_samples=int(native[:,-1].sum()),
        external_correction_enabled=bool(counts['external']),errors=None,
        environment=dict(python=sys.version,platform=platform.platform()),binary_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        schedule='each IMU row: attitude, magnetic, predict, range, barometer, flow, external; not main interrupt phases',
        gyro_alignment='interval-linear-v1: mean over delayed optical interval; max IMU gap 8ms, max newest hold 2ms; no oldest extrapolation',
        method_notes=['flight_six_axis and flight_magnetic run the same compiled on-board Navigation/FlowVelocity; only attitude magnetic observations differ',
                      'fixed_gain_candidate is host research code, not the original C complementary implementation',
                      'fixed-gain candidate shares six-axis attitude and timestamp/physical flow gating; no covariance and no delayed external compensation',
                      'host timing includes instrumentation, excludes parsing/output, and is not STM32 WCET',
                      'six-axis yaw starts at zero; magnetic declination and external/reference coordinates must use that same field frame'])
    reference_fields=('ref_x','ref_y','ref_h','ref_vx','ref_vy','ref_climb')
    if any(any(row.get(k) not in (None,'') for k in reference_fields) for row in rows):
        reference=[];valid=[]
        for row in rows:
            flag=row.get('reference_valid')
            if flag not in ('0','1',0,1,False,True):raise ValueError('Reference data needs explicit reference_valid 0/1')
            good=flag in ('1',1,True);valid.append(good)
            reference.append([float(row[k]) for k in reference_fields] if good else [0]*6)
        reference=np.array(reference);valid=np.array(valid)
        if not np.isfinite(reference).all() or not valid.any():raise ValueError('No finite valid reference rows')
        def metrics(v):return dict(rmse=float(np.sqrt(np.mean(v*v))),p95=float(np.quantile(np.abs(v),.95,method='higher')),maximum=float(np.max(np.abs(v))))
        report['errors']={name:dict(valid_samples=int(valid.sum()),invalid_samples=int((~valid).sum()),
            fields={k:metrics((value[:,:6]-reference)[valid,i]) for i,k in enumerate(STATE[:6])},
            position_norm_m=metrics(np.linalg.norm((value[:,:3]-reference[:,:3])[valid],axis=1))) for name,value in outputs.items()}
        if all(all(row.get(k) not in (None,'') for k in ('ref_roll_deg','ref_pitch_deg','ref_yaw_deg')) for row in rows):
            attitude=np.array([[float(row[k]) for k in ('ref_roll_deg','ref_pitch_deg','ref_yaw_deg')] for row in rows])
            for name in NAMES[:2]:report['errors'][name]['attitude']=orientation_errors(np.degrees(outputs[name][valid,6:9]),attitude[valid])
    report['health']={name:dict(horizontal_valid_fraction=float(np.mean(value[:,9 if name!=NAMES[2] else 6])),
        vertical_valid_fraction=float(np.mean(value[:,10 if name!=NAMES[2] else 7]))) for name,value in outputs.items()}
    return t,outputs,report

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--reference-metadata',type=Path);p.add_argument('--configuration',type=Path);a=p.parse_args(argv)
    with a.input.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    config=json.loads(a.configuration.read_text(encoding='utf-8-sig')) if a.configuration else {}
    t,outputs,report=compare(rows,**config);report['input_sha256']=hashlib.sha256(a.input.read_bytes()).hexdigest()
    report['reference_metadata']=json.loads(a.reference_metadata.read_text(encoding='utf-8-sig')) if a.reference_metadata else {'kind':'unspecified; diagnostic only'}
    paths=[ROOT/'research/fusion.py',ROOT/'research/fusion_native.cpp',ROOT/'work/自主飞行程序/User/Core/Estimation.cpp',ROOT/'work/自主飞行程序/User/Core/Flow.cpp']
    report['source_sha256']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    a.output.mkdir(parents=True,exist_ok=True)
    (a.output/'report.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    with (a.output/'estimates.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['t',*(f'{name}_{k}' for name in NAMES for k in (STATE if name!=NAMES[2] else (*STATE[:6],*STATE[9:11])))])
        for i,time_ in enumerate(t):w.writerow([time_,*(v for name in NAMES for v in outputs[name][i])])
    print(a.output/'report.json');return 0
if __name__=='__main__':raise SystemExit(main())
