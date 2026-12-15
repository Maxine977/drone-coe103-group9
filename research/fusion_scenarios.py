"""Generate explicitly synthetic, repeatable fusion experiments and run replay.

No generated data is a measured calibration or independent flight result.
"""
from __future__ import annotations
import argparse
import copy
import csv
import json
import math
from pathlib import Path
import numpy as np
from .fusion import FIELDS,main as replay

def generate(seconds=24,seed=9):
    if not math.isfinite(seconds) or not 16<=seconds<=120:raise ValueError('Scenario duration must be 16..120 seconds')
    rows=[];count=np.zeros(2);scale=.002131944;rng=np.random.default_rng(seed)
    for i in range(round(seconds/.008)):
        u=i*.008;t=round(1+u,6);yaw=.4*math.sin(.2*u);c,s=math.cos(yaw),math.sin(yaw)
        position=np.array([.5*(1-math.cos(.3*u)),.3*math.sin(.2*u)])
        velocity=np.array([.15*math.sin(.3*u),.06*math.cos(.2*u)])
        acceleration=np.array([.045*math.cos(.3*u),-.012*math.sin(.2*u)])
        body=np.array([[c,s],[-s,c]]);down_xy=-(body@acceleration)/9.80665
        count-=(body@velocity)*.008/(.477*scale);delta=np.trunc(count);count-=delta
        row=dict(t=t,ax_g=down_xy[0],ay_g=down_xy[1],az_g=1,gx_rad_s=0,gy_rad_s=0,gz_rad_s=.08*math.cos(.2*u)+.01,
            flow_t=t,dx=int(delta[0]),dy=int(delta[1]),quality=100,observation=63,motion=128 if delta.any() else 0,shutter=100,flow_dt=.008,
            ref_x=position[0],ref_y=position[1],ref_h=.477,ref_vx=velocity[0],ref_vy=velocity[1],ref_climb=0,
            reference_valid=1,ref_roll_deg=0,ref_pitch_deg=0,ref_yaw_deg=math.degrees(yaw))
        if i%5==0:row.update(range_t=t,range_m=.477+rng.normal(0,.002),mag_t=t,mx=50*c,my=-50*s,mz=0)
        if i%4==0:row.update(baro_t=t,baro_height_m=.04*math.sin(.1*u)+rng.normal(0,.005))
        rows.append(row)
    scenarios={name:copy.deepcopy(rows) for name in ('clean','dropout','mag_magnitude','mag_rotated','external_correction')}
    for row in scenarios['dropout']:
        if 9<=row['t']<=12:
            for key in ('range_t','range_m','baro_t','baro_height_m','flow_t','dx','dy','quality','observation','motion','shutter','flow_dt'):row.pop(key,None)
    for row in scenarios['mag_magnitude']:
        if 9<=row['t']<=16 and 'mx' in row:row['mx']*=2;row['my']*=2
    for row in scenarios['mag_rotated']:
        if 9<=row['t']<=16 and 'mx' in row:
            x,y=row['mx'],row['my'];row['mx']=math.cos(.3)*x-math.sin(.3)*y;row['my']=math.sin(.3)*x+math.cos(.3)*y
    for i,row in enumerate(scenarios['external_correction']):
        if i%10==0:row.update(external_t=row['t'],external_x=row['ref_x']+rng.normal(0,.005),external_y=row['ref_y']+rng.normal(0,.005),external_h=.477,external_variance=.01)
    return scenarios

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--seconds',type=float,default=24);p.add_argument('--seed',type=int,default=9);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True);config=a.output/'configuration.json';config.write_text(json.dumps({'delay_ms':0}),encoding='utf-8')
    summary={}
    for name,rows in generate(a.seconds,a.seed).items():
        path=a.output/(name+'.csv');metadata=a.output/(name+'.reference.json')
        fields=[*FIELDS,*(k for k in rows[0] if k.startswith('ref_') or k=='reference_valid')]
        with path.open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
        metadata.write_text(json.dumps(dict(kind='synthetic',source='analytic trajectory; generated, not measured',seed=a.seed,
            time_alignment='same generated clock',control_reference='external_correction uses synthetic truth plus noise; never independent scoring evidence')),encoding='utf-8')
        out=a.output/name;replay([str(path),'--configuration',str(config),'--reference-metadata',str(metadata),'--output',str(out)])
        result=json.loads((out/'report.json').read_text(encoding='utf-8'))
        summary[name]={key:result[key] for key in ('errors','health','native','magnetic_accepted_samples')}
    (a.output/'summary.json').write_text(json.dumps(summary,allow_nan=False,indent=2),encoding='utf-8')
    print(a.output/'summary.json');return 0
if __name__=='__main__':raise SystemExit(main())
