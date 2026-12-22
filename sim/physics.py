"""Drive the actual board main and all cascaded loops with a six-DOF plant.

One fresh process per run; host execution timing is not firmware WCET. Model
truth, board estimate and targets are logged separately. This CLI never scores
synthetic positions as independent flight measurements.
"""
from __future__ import annotations
import argparse
from collections import deque
from contextlib import ExitStack
import ctypes as C
import csv
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import time
import numpy as np
from .rigid_body import Parameters,RigidBody,G,euler,matrix
from .reference_link import ReferenceOptions,ReferenceLink
from .navigation_capture import NavigationCapture
from .court import Court, CourtOptics

ROOT=Path(__file__).resolve().parents[1]
class Plan(C.Structure):
    _fields_=[('count',C.c_uint8),('cruise_height',C.c_float),('speed',C.c_float),
              ('acceleration',C.c_float),('dwell',C.c_float),('fence',C.c_float),('timeout',C.c_float),('waypoint',(C.c_float*3)*16),
              ('arrival_radius',C.c_float),('arrival_speed',C.c_float)]

class Board:
    def __init__(self, path=None):
        path=path or ROOT/'build/host'/('g9_board.dll' if os.name=='nt' else 'libg9_board.so')
        self.lib=C.CDLL(str(path));self.path=path
        self.lib.Board_Init.restype=C.c_int
        if not self.lib.Board_Init():raise RuntimeError('Board main static state requires a fresh process per simulation')
        self.lib.Board_Step.argtypes=[C.c_uint32,C.POINTER(C.c_float),C.c_uint32,C.POINTER(C.c_float)];self.lib.Board_Step.restype=C.c_int
        self.lib.Board_Command.argtypes=[C.c_uint8];self.lib.Board_Command.restype=C.c_int
        self.lib.Board_Mode.restype=C.c_int
        self.lib.Board_Remote.argtypes=[C.c_int8,C.c_int8,C.c_int8,C.c_uint8]
        self.lib.Board_Plan.argtypes=[C.POINTER(Plan)];self.lib.Board_Plan.restype=C.c_int
        self.lib.Board_Parameter.argtypes=[C.c_uint16,C.c_float];self.lib.Board_Parameter.restype=C.c_int
        self.lib.Board_Apply.restype=C.c_int
        self.lib.Board_SerialWrite.argtypes=[C.POINTER(C.c_uint8),C.c_uint16];self.lib.Board_SerialWrite.restype=C.c_int
        self.lib.Board_SerialRead.argtypes=[C.POINTER(C.c_uint8)];self.lib.Board_SerialRead.restype=C.c_int
        self.wire_reply=(C.c_uint8*32)()
        self.input=(C.c_float*15)();self.output=(C.c_float*40)()
    def configure(self,side,height,dwell=2.,patch=None,width=None,arrival_radius=.25,arrival_speed=.12):
        width = side if width is None else width
        for id_,value in (patch or {}).items():
            if not self.lib.Board_Parameter(int(id_),float(value)):raise ValueError(f'Parameter rejected: {id_}')
        if patch and self.lib.Board_Apply()!=0:raise ValueError('Configuration Apply failed')
        plan=Plan();plan.count=4;plan.cruise_height=height;plan.speed=min(.4,(patch or {}).get(2,.4));plan.acceleration=.3;plan.dwell=dwell;plan.fence=max(6,side+.25,width+.25);plan.timeout=300
        plan.arrival_radius=arrival_radius;plan.arrival_speed=arrival_speed
        for i,(x,y) in enumerate(((side,0),(side,width),(0,width),(0,0))):plan.waypoint[i][:]=(x,y,height)
        if not self.lib.Board_Plan(C.byref(plan)):raise ValueError('Plan rejected')
    def queue_bytes(self,data):
        if not 1<=len(data)<=128:raise ValueError('Serial injection must contain 1..128 bytes')
        raw=(C.c_uint8*len(data)).from_buffer_copy(data)
        return bool(self.lib.Board_SerialWrite(raw,len(data)))
    def read_bytes(self):
        count=self.lib.Board_SerialRead(self.wire_reply)
        return bytes(self.wire_reply[:count]) if count else b''
    def step(self,now,values,missing):
        self.input[:]=values
        if not self.lib.Board_Step(now,self.input,missing,self.output):raise ValueError('Board boundary rejected step')
        return np.array(self.output)

class Sensors:
    """One millisecond of sensor motion. Only hardware reads consume flow counts."""
    def __init__(self,parameters,seed,court=None):
        self.court = CourtOptics(court, seed) if court else None
        self.rng=np.random.default_rng(seed)
        self.flow=np.zeros(2)
        self.delayed=deque(maxlen=parameters.flow_delay_ms+1)

    def step(self,board,plant,tick,voltage,missing=0):
        p=plant.p
        rot=matrix(plant.q)
        rate,slant=plant.optics(rot)
        quality = 100
        if self.court:
            rate, quality = self.court.sample(plant, rot, tick)
        self.delayed.append((rate, quality))
        rate, quality = self.delayed[0]
        self.flow+=rate*.001
        counts=np.clip(np.trunc(self.flow),-32768,32767)
        down=plant.down(rot)+p.accel_bias_g+self.rng.normal(0,p.accel_noise_g,3)
        gyro=plant.omega+p.gyro_bias_rad_s+self.rng.normal(0,p.gyro_noise_rad_s,3)
        slant+=self.rng.normal(0,p.range_noise_m)
        pressure=101325*(1-(-plant.position[2]+self.rng.normal(0,p.baro_noise_m))/44330)**5.255
        mag=rot.T@np.asarray(p.magnetic_world)
        out=board.step(tick,[*down,*gyro,slant,pressure,voltage,*counts,*mag,quality],missing)
        if out[33]:self.flow-=counts
        return out


def run(parameters,output,*,seconds=160.,side=5.,width=None,height=1.,yaw=0.,seed=9,fault='none',fault_at=20.,patch=None,external=None,navigation_trace=False,court=None):
    if width is None:width = 3.5 if side==5. else side
    if not .05<=width<=10:raise ValueError('Invalid Y side')
    if not 3<seconds<=600 or not .05<=side<=10 or not .12<=height<=2:raise ValueError('Scenario outside supported domain')
    if fault not in ('none','flow','range','barometer','vertical','imu','rc','battery','manual','motor'):raise ValueError('Unknown fault')
    if not math.isfinite(yaw) or not math.isfinite(fault_at) or fault_at<0:raise ValueError('Invalid heading/fault time')
    external=(external or ReferenceOptions()).validate()
    parameters.validate();plant=RigidBody(parameters,yaw);board=Board();board.configure(side,height,patch=patch,width=width)
    # Six-axis firmware seeds yaw=0. Its field x axis is the initial body heading.
    field_rotation=np.array([[math.cos(yaw),math.sin(yaw)],[-math.sin(yaw),math.cos(yaw)]])
    sensors=Sensors(parameters,seed,court);output=Path(output);output.mkdir(parents=True,exist_ok=True)
    pwm=np.zeros(4);started=False;mission_was_active=False;peak_tilt=0.;peak_speed=0.;saturated=0;states=set();reason=0;out=np.zeros(40)
    started_host=time.perf_counter();trace=output/'trajectory.csv';stop_cause='duration limit';sensor_misses=0;board_stop_ms=None
    columns=['t','x','y','z','vx','vy','vz','roll','pitch','yaw','est_x','est_y','est_z','est_vx','est_vy','est_vz',
             'est_roll','est_pitch','est_yaw','target_x','target_y','target_z','command_forward','command_right','command_climb',
             'roll_target_deg','pitch_target_deg','yaw_target_deg','rate_roll_out','rate_pitch_out','rate_yaw_out','throttle',
             'pwm1','pwm2','pwm3','pwm4','state','wp','run_state','horizontal_valid','vertical_valid','reason','autonomous']
    phase_names=('IDLE','TAKEOFF','TRACK','DWELL','LAND','DONE','FAULT','RETURN','HOLD')
    with ExitStack() as files:
        f=files.enter_context(trace.open('w',newline='',encoding='utf-8-sig'))
        reference=ReferenceLink(board,external,seed,files.enter_context((output/'external-wire.jsonl').open('w',encoding='utf-8'))) if external.enabled else None
        navigation=files.enter_context(NavigationCapture(board,output/'navigation')) if navigation_trace else None
        writer=csv.writer(f);writer.writerow(columns)
        for tick in range(1,int(seconds*1000)+1):
            now=tick/1000;injected=now>=fault_at;voltage=2.7 if fault=='battery' and injected else parameters.nominal_voltage
            actual_pwm=pwm.copy()
            if fault=='motor' and injected:actual_pwm[0]=0
            plant.step(actual_pwm,.001,voltage);angles=euler(plant.q)
            missing=0
            if injected:missing={'imu':1,'range':2,'barometer':4,'vertical':6,'flow':8}.get(fault,0)
            if tick%20==0 and not (fault=='rc' and injected):board.lib.Board_Remote(0,30 if fault=='manual' and injected else 0,0,0)
            if reference:reference.before(tick,[*(field_rotation@plant.position[:2]),-plant.position[2]])
            out=sensors.step(board,plant,tick,voltage,missing)
            if navigation:navigation.after(tick)
            if reference:reference.after(tick)
            pwm=out[4:8];phase=int(out[1]);states.add(phase)
            if tick==2000:
                if board.lib.Board_Command(1)!=0 or board.lib.Board_Command(2)!=0:raise RuntimeError('Actual main refused to arm/start after sensor settling')
                started=True
            if out[37]:mission_was_active=True
            if now>2:
                peak_tilt=max(peak_tilt,float(np.max(np.abs(angles[:2]))));peak_speed=max(peak_speed,float(np.linalg.norm(plant.velocity)))
                saturated+=int(np.any((pwm<=0)|(pwm>=100)));sensor_misses+=int(not(out[30] and out[31]));reason=int(out[32])
            if tick%8==0:
                local_yaw=(angles[2]-yaw+math.pi)%(2*math.pi)-math.pi
                writer.writerow([now,*(field_rotation@plant.position[:2]),-plant.position[2],*(field_rotation@plant.velocity[:2]),-plant.velocity[2],*angles[:2],local_yaw,
                    *out[8:23],*out[23:30],*pwm,phase_names[phase],int(out[2]),int(out[0]),int(out[30]),int(out[31]),reason,
                    int(out[37] and not(fault=='manual' and injected))])
            if started and mission_was_active and out[0]==0 and tick>2100 and board_stop_ms is None:
                board_stop_ms=tick
                stop_cause='route complete and board stopped' if phase==5 and int(out[3])==4 and reason==0 else 'board stopped before route completion'
            if board_stop_ms is not None and tick-board_stop_ms>=2000:break
            if np.linalg.norm(plant.position)>50:stop_cause='model envelope';break
        # Continue rotor coast and ballistic motion for two seconds after STOP.
    report=dict(schema='g9.physics.v1',model=asdict(parameters),model_is_measured=False,seed=seed,
        scenario=dict(seconds=seconds,side=side,width=width,height=height,yaw_rad=yaw,fault=fault,fault_at=fault_at,parameter_patch=patch or {},external_reference=asdict(external)),
        external_reference=reference.summary() if reference else {'enabled':False},
        navigation_trace=navigation.summary() if navigation else {'enabled':False},
        elapsed_s=now,host_seconds=time.perf_counter()-started_host,stop_cause=stop_cause,
        mission_done=int(out[1])==5 and int(out[3])==4 and reason==0,board_stop_s=board_stop_ms/1000 if board_stop_ms else None,
        completed_nodes=int(out[3]),final_truth=[*(field_rotation@plant.position[:2]),-plant.position[2]],
        final_estimate=out[8:11].tolist(),final_return_error_m=float(np.linalg.norm(plant.position[:2])),
        maximum_tilt_deg=math.degrees(peak_tilt),maximum_speed_mps=peak_speed,saturated_motor_sample_fraction=saturated/max(1,tick-2000),
        invalid_navigation_sample_fraction=sensor_misses/max(1,tick-2000),ground_impacts=plant.impacts,
        visited_states=[phase_names[s] for s in sorted(states)],last_reason=reason,
        binary_sha256=hashlib.sha256(board.path.read_bytes()).hexdigest(),
        source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
                      [ROOT/'sim/board.c',ROOT/'sim/rigid_body.py',ROOT/'sim/physics.py',ROOT/'sim/reference_link.py',ROOT/'work/自主飞行程序/User/main.c']},
        trace_sha256=hashlib.sha256(trace.read_bytes()).hexdigest(),
        truth_frame='field x is initial body heading; output z is height UP; internal plant uses NED/FRD',
        limitations=['Hypothetical parameters; not proof of real flight stability','Support plane does not model tipping, bounce or ground effect',
                     'Central optical ray over flat ground, empirical rotation scale, no texture or lens distortion','No peripheral/electrical timing or RC/RF collision model',
                     'Board STOP event is not a guaranteed physical landing'])
    if court:
        opt = sensors.court
        report['court'] = dict(spec=asdict(court), frames=opt.frames, with_line=opt.with_line, weak=opt.weak)
        report['court'].update(court_metrics(trace))
        report['source_sha256']['sim/court.py'] = hashlib.sha256((ROOT/'sim/court.py').read_bytes()).hexdigest()
        report['limitations'][2] = 'Synthetic dot and stripe matcher, assumed contrast, mode 0, quality proxy, no lens distortion'
    (output/'report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    return report

def court_metrics(trace):
    """Separate tracking the estimated position from reaching a physical node."""
    errors, dwell = [], {}
    current = None
    with Path(trace).open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            if row['state'] != 'DWELL':
                current = None
            if row['state'] not in ('TRACK', 'DWELL'):
                continue
            x, y = float(row['x']), float(row['y'])
            errors.append(math.hypot(x - float(row['est_x']), y - float(row['est_y'])))
            if row['state'] == 'DWELL':
                if current != row['wp']:
                    current = row['wp']
                    dwell[current] = deque(maxlen=125)
                dwell[current].append(math.hypot(x - float(row['target_x']), y - float(row['target_y'])))
    return dict(track_samples=len(errors),
                initial_xy_error_m=errors[0] if errors else None,
                track_xy_rmse_m=math.sqrt(sum(e*e for e in errors) / len(errors)) if errors else None,
                dwell_last_second_p95_m={wp: float(np.percentile(vals, 95)) for wp, vals in dwell.items()
                                         if len(vals) == 125})

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--model',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=160);p.add_argument('--side',type=float,default=5);p.add_argument('--height',type=float,default=1.)
    p.add_argument('--yaw-deg',type=float,default=0);p.add_argument('--seed',type=int,default=9)
    p.add_argument('--width',type=float,help='Y side in metres (3.5 for the 5 m course, otherwise same as X)')
    p.add_argument('--fault',default='none',choices=('none','flow','range','barometer','vertical','imu','rc','battery','manual','motor'));p.add_argument('--fault-at',type=float,default=20)
    p.add_argument('--parameter-patch',type=Path)
    p.add_argument('--court',type=Path,help='Flat floor dot and stripe scenario JSON')
    p.add_argument('--external-position',action='store_true',help='synthetic truth observations through actual serial protocol')
    p.add_argument('--navigation-trace',action='store_true',help='host-only bounded navigation snapshots and per-tick call counts')
    p.add_argument('--external-period-ms',type=int,default=40)
    p.add_argument('--external-latency-ms',type=int,default=40)
    p.add_argument('--external-jitter-ms',type=int,default=0)
    p.add_argument('--external-sigma-m',type=float,default=.02)
    p.add_argument('--external-drop-start',type=float)
    p.add_argument('--external-drop-seconds',type=float,default=0)
    p.add_argument('--external-outlier-at',type=float)
    a=p.parse_args()
    external=ReferenceOptions(a.external_position,a.external_period_ms,a.external_latency_ms,a.external_jitter_ms,
        a.external_sigma_m,a.external_drop_start,a.external_drop_seconds,a.external_outlier_at)
    patch=json.loads(a.parameter_patch.read_text(encoding='utf-8-sig')) if a.parameter_patch else None
    court = Court(**json.loads(a.court.read_text(encoding='utf-8-sig'))) if a.court else None
    r=run(Parameters.load(a.model),a.output,seconds=a.seconds,side=a.side,width=a.width,height=a.height,yaw=math.radians(a.yaw_deg),seed=a.seed,fault=a.fault,fault_at=a.fault_at,patch=patch,external=external,navigation_trace=a.navigation_trace,court=court)
    print(json.dumps({k:r[k] for k in ('stop_cause','elapsed_s','completed_nodes','final_return_error_m','maximum_tilt_deg')},indent=2))
    return 0
if __name__=='__main__':raise SystemExit(main())
