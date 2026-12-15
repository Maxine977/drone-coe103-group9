"""Replay measured PWM/voltage through the plant and compare independent motion.

This does not tune the model or certify a real aircraft. Input PWM is held over
each following interval. Reference measurements never correct the prediction
after initialization. The initial rotor speeds must be supplied explicitly.
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from sim.rigid_body import Parameters,RigidBody,euler,from_euler

REFERENCE=('x','y','height','vx','vy','climb','roll_deg','pitch_deg','yaw_deg','gx_rad_s','gy_rad_s','gz_rad_s')

def validate(model,input_path,initial_rotor_speeds,metadata_path,output):
    metadata=json.loads(Path(metadata_path).read_text(encoding='utf-8-sig'))
    for key in ('source','time_alignment_record','reference_validation_record','initial_state_record'):
        if not isinstance(metadata.get(key),str) or not metadata[key].strip():raise ValueError(f'Reference metadata missing {key}')
    with Path(input_path).open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    if len(rows)<3:raise ValueError('At least three input/reference samples required')
    required=('t','pwm1','pwm2','pwm3','pwm4','voltage',*REFERENCE)
    values=np.array([[float(row[k]) for k in required] for row in rows])
    if not np.isfinite(values).all():raise ValueError('Model comparison requires finite measured samples')
    intervals=np.diff(values[:,0])
    if np.any(intervals<=0) or np.max(intervals)>.020001:raise ValueError('PWM samples must be monotonic with <=20ms gaps')
    if np.any((values[:,1:5]<0)|(values[:,1:5]>100)) or np.any(values[:,5]<=0):raise ValueError('PWM/voltage outside physical range')
    speed=np.asarray(initial_rotor_speeds,dtype=float)
    if speed.shape!=(4,) or not np.isfinite(speed).all() or np.any(speed<0):raise ValueError('Explicit four initial rotor speeds (rad/s) required')
    first=dict(zip(required,values[0]));plant=RigidBody(model)
    plant.position=np.array([first['x'],first['y'],-first['height']]);plant.velocity=np.array([first['vx'],first['vy'],-first['climb']])
    plant.q=from_euler(*(math.radians(first[k]) for k in ('roll_deg','pitch_deg','yaw_deg')))
    plant.omega=np.array([first[k] for k in ('gx_rad_s','gy_rad_s','gz_rad_s')]);plant.rotor_speed=speed.copy()
    predicted=[]
    def sample():return np.r_[plant.position[:2],-plant.position[2],plant.velocity[:2],-plant.velocity[2],np.degrees(euler(plant.q)),plant.omega]
    predicted.append(sample())
    for i,dt in enumerate(intervals):
        count=math.ceil(dt/.001)
        for _ in range(count):plant.step(values[i,1:5],dt/count,values[i,5])
        predicted.append(sample())
    predicted=np.asarray(predicted);reference=values[:,6:];error=predicted-reference;error[:,6:9]=(error[:,6:9]+180)%360-180
    def metrics(vector):
        vector=np.asarray(vector,dtype=float)
        return dict(rmse=float(np.sqrt(np.mean(vector**2))),p95=float(np.quantile(np.abs(vector),.95,method='higher')),maximum=float(np.max(np.abs(vector))))
    # Exclude initialized row from metrics: it was supplied, not predicted.
    angular=[]
    for a,b in zip(predicted[1:,6:9],reference[1:,6:9]):
        qa=from_euler(*np.radians(a));qb=from_euler(*np.radians(b));angular.append(math.degrees(2*math.acos(min(1.,abs(float(qa@qb))))))
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    with (output/'prediction.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f);writer.writerow(['t',*('pred_'+k for k in REFERENCE),*('ref_'+k for k in REFERENCE)])
        for t,a,b in zip(values[:,0],predicted,reference):writer.writerow([t,*a,*b])
    report=dict(schema='g9.model_validation.v1',model=asdict(model),reference=metadata,samples=len(values)-1,
        input_sha256=hashlib.sha256(Path(input_path).read_bytes()).hexdigest(),initial_rotor_speed_rad_s=speed.tolist(),
        field_errors={name:metrics(error[1:,i]) for i,name in enumerate(REFERENCE)},
        position_norm_m=metrics(np.linalg.norm(error[1:,:3],axis=1)),attitude_geodesic_deg=metrics(angular),
        model_hash=hashlib.sha256(json.dumps(asdict(model),sort_keys=True).encode()).hexdigest(),
        reference_truth_verified=False,initialization='first measured position/velocity/attitude/body-rate plus explicit rotor speeds',
        input_hold='previous-row PWM and voltage; maximum integration substep 1ms',
        limitations=['No automatic time-offset or axis fitting','Initial state supplied only once; trajectory is open-loop prediction',
                     'Reported errors validate only the supplied recording; metadata truth is not verified'])
    (output/'report.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv',type=Path);p.add_argument('--model',type=Path,required=True)
    p.add_argument('--reference-metadata',type=Path,required=True);p.add_argument('--initial-rotor-speeds',type=float,nargs=4,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    r=validate(Parameters.load(a.model),a.csv,a.initial_rotor_speeds,a.reference_metadata,a.output)
    print(json.dumps({k:r[k] for k in ('samples','position_norm_m','attitude_geodesic_deg')},indent=2));return 0
if __name__=='__main__':raise SystemExit(main())
