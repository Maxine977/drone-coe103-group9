"""Repeatable trim experiments using the actual 1 kHz ISR and hypothetical plant."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from sim.physics import Board, Sensors, ROOT
from sim.rigid_body import Parameters, RigidBody, euler
import sys

DEFAULT_BOARD = ROOT/'build/host'/('g9_board.dll' if sys.platform == 'win32' else 'libg9_board.so')

CASES = ('level', 'cg', 'motor', 'prop', 'tilt', 'combined', 'mirror', 'change', 'alt', 'auto')


def model(name):
    p = Parameters()
    gain = [1., 1., 1., 1.]
    speed = list(p.maximum_speed_rad_s)
    cg = np.zeros(3)
    tilt = 0.
    if name == 'cg':
        cg[1] = .001
    if name == 'motor':
        speed[1] *= .95
    if name == 'prop':
        gain[3] = .90
    if name == 'tilt':
        tilt = 1.
    if name in ('combined', 'mirror', 'auto', 'alt', 'change'):
        sign = -1 if name == 'mirror' else 1
        cg[:2] = [.00045, sign*.00065]
        speed[1 if sign > 0 else 0] *= .97
        gain[3 if sign > 0 else 2] = .96
        tilt = sign*.65
        p = replace(p, gyro_noise_rad_s=.003, accel_noise_g=.003, range_noise_m=.002,
                    baro_noise_m=.025, flow_delay_ms=56)
    a = math.radians(tilt)
    return replace(p, rotor_positions_m=tuple(map(tuple, np.asarray(p.rotor_positions_m)-cg)),
                   imu_position_m=tuple(np.asarray(p.imu_position_m)-cg),
                   maximum_speed_rad_s=tuple(speed),
                   thrust_coefficients=tuple(np.asarray(p.thrust_coefficients)*gain),
                   thrust_axes=((0., math.sin(a), -math.cos(a)),)*4)


def trial(args):
    name, path, seconds, seed, saved = args
    p = model(name)
    plant = RigidBody(p)
    board = Board(path)
    patch = {114:.02,115:.003,117:.02,118:.003} if saved else None
    board.configure(5, .477, patch=patch, width=3.5)
    sensors = Sensors(p, seed)
    rows = []
    pwm = np.zeros(4)
    for ms in range(1, int(seconds*1000)+1):
        if ms % 20 == 0:
            key = 4 if ms == 700 and name not in ('alt','auto') else int(ms == 900)
            lift = 68 if 1000 <= ms < 2600 and name != 'auto' else 0
            board.lib.Board_Remote(lift, 0, 0, key)
        if name == 'change' and ms == 5500:
            # Remove the right motor's speed deficit and reduce the opposite motor.
            plant.p.maximum_speed_rad_s = (5044., 5200., 5200., 5200.)
        plant.step(pwm)
        out = sensors.step(board, plant, ms, 3.9)
        if ms == 1000 and name == 'auto' and board.lib.Board_Command(2):
            raise RuntimeError('Start refused')
        pwm = out[4:8]
        if ms >= 1100 and ms % 8 == 0:
            rows.append([ms/1000, *plant.position[:2], -plant.position[2], *plant.velocity[:2],
                         *np.degrees(euler(plant.q)[:2]), *out[23:25], *pwm,
                         board.lib.Board_Mode(), out[0], out[1], out[30]])
    a = np.array(rows)
    airborne = a[a[:,3] >= .16]
    if not len(airborne):
        raise RuntimeError(f'{name} never lifted')
    tail = a[a[:,0] > seconds-2]
    route = a[a[:,16] == 2]
    takeoff = a[a[:,16] == 1] if name == 'auto' else a
    speed = np.linalg.norm(tail[:,4:6],axis=1)
    drift = np.linalg.norm(a[:,1:3],axis=1)
    cmd = a[:,8:10]
    return dict(case=name, peak_m=drift.max(), final_m=drift[-1], peak_deg=np.abs(a[:,6:8]).max(),
                launch_m=np.linalg.norm(takeoff[:,1:3],axis=1).max(),
                track_s=float(route[0,0]) if len(route) else None,
                fault=bool(np.any(a[:,16]==6)),
                speed_rms_mps=np.sqrt(np.mean(speed**2)), ripple_deg=tail[:,6:8].std(axis=0).max(),
                step_deg=np.abs(np.diff(cmd, axis=0)).max(), peak_cmd_deg=np.abs(cmd).max(),
                final_height_m=a[-1,3], mode=int(a[-1,14]), run=int(a[-1,15]),
                mission=int(a[-1,16]), valid_fraction=airborne[:,17].mean(),
                roll_pwm=((tail[:,10]+tail[:,12]-tail[:,11]-tail[:,13])/4).mean(),
                right_m=a[-1,2], peak_speed_mps=np.linalg.norm(a[:,4:6],axis=1).max())


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--board',type=Path,default=DEFAULT_BOARD)
    cli.add_argument('--output',type=Path,required=True)
    cli.add_argument('--cases',nargs='+',choices=CASES,default=CASES)
    cli.add_argument('--seconds',type=float,default=10.)
    cli.add_argument('--seed',type=int,default=9)
    cli.add_argument('--saved',action='store_true')
    cli.add_argument('-j',type=int,default=3)
    args=cli.parse_args()
    if not 4 <= args.seconds <= 60 or args.j < 1:
        cli.error('Expected 4..60 seconds and a positive worker count')
    tasks=[(name,args.board.resolve(),args.seconds,args.seed,args.saved) for name in args.cases]
    # main.c owns process-static state. Each flight gets a fresh instance.
    with ProcessPoolExecutor(max_workers=args.j,max_tasks_per_child=1) as pool:
        results=[]
        for row in pool.map(trial,tasks):
            results.append(row)
            print(row['case'], ' '.join(f'{row[k]:.4f}' for k in
                  ('peak_m','speed_rms_mps','peak_deg','ripple_deg','step_deg','roll_pwm')),
                  row['mode'],row['run'],row['mission'],flush=True)
    report=dict(model='hypothetical', seconds=args.seconds,seed=args.seed,saved=args.saved,
                board_sha256=hashlib.sha256(args.board.read_bytes()).hexdigest(),results=results)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')


if __name__ == '__main__':
    main()
