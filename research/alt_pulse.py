"""Repeatable manual ALT impulse test against the compiled board. No hardware I/O."""
import argparse
import csv
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import numpy as np
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody, euler


def metrics(trace):
    """Angle is referenced to its pre-pulse mean, not to a fitted waveform."""
    t, angle, estimate, rate, effort, height = trace[:, :6].T
    after = t >= 0
    dev = np.abs(angle - angle[~after].mean())
    outside = t[after & (dev > .5)]
    return dict(peak_deg=dev[after].max(), peak_dps=np.abs(rate[after]).max(),
                peak_rate_output=np.abs(effort[after]).max(),
                angle_error_peak_deg=np.abs(estimate[after]-angle[after]).max(),
                tail_rms_deg=np.sqrt(np.mean(dev[t >= .5]**2)),
                last_outside_half_deg_s=outside[-1] if len(outside) else 0.,
                height_excursion_m=np.abs(height[after]-height[~after].mean()).max(),
                saturated_fraction=np.mean((trace[after, 6:] <= 0) | (trace[after, 6:] >= 100)))


def run(model, output, axis='pitch', pulse=.002, patch=None, seed=9):
    index = ('roll', 'pitch').index(axis)
    plant = RigidBody(model)
    sensors = Sensors(model, seed)
    board = Board()
    board.configure(.3, .48, patch=patch)
    pwm = np.zeros(4)
    torque = np.zeros(3)
    rows = []
    for tick in range(1, 9001):
        # 25 ms rectangular torque, not a commanded stick or a synthetic sinc.
        torque[index] = pulse if 6000 <= tick < 6025 else 0.
        plant.step(pwm, torque=torque)
        if tick % 20 == 0:
            board.lib.Board_Remote(50 if 2020 <= tick < 4000 else 0, 0, 0, 0)
        out = sensors.step(board, plant, tick, model.nominal_voltage)
        if tick == 2000 and board.lib.Board_Command(1) != 0:
            raise RuntimeError('Board refused READY')
        pwm = out[4:8]
        if tick >= 5500:
            if (board.lib.Board_Mode() != 1 or out[0] != 2 or out[37] or not out[31]
                    or -plant.position[2] < .15 or out[23+index] != 0):
                raise RuntimeError(f'Invalid manual ALT test at {tick} ms')
            rows.append([(tick-6000)/1000, np.degrees(euler(plant.q)[index]),
                         np.degrees(out[14+index]), np.degrees(plant.omega[index]),
                         out[26+index], -plant.position[2], *pwm])
    output.mkdir(exist_ok=True, parents=True)
    with (output/'trace.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['s','angle_deg','estimate_deg','rate_dps','rate_output','height_m',
                         'pwm1','pwm2','pwm3','pwm4'])
        writer.writerows(rows)
    result = metrics(np.asarray(rows))
    report = dict(model=asdict(model), seed=seed, axis=axis, torque_nm=pulse,
                  width_ms=25, patch=patch or {}, metrics=result, hardware_tested=False,
                  binary_sha256=hashlib.sha256(board.path.read_bytes()).hexdigest())
    (output/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf8')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=Path('examples/rigid-body-hypothetical.json'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--axis', choices=['roll','pitch'], default='pitch')
    parser.add_argument('--torque', type=float, default=.002)
    parser.add_argument('--motor-ms', type=float)
    parser.add_argument('--patch', type=Path)
    parser.add_argument('--seed', type=int, default=9)
    args = parser.parse_args()
    model = Parameters.load(args.model)
    if args.motor_ms is not None:
        model = replace(model, motor_tau_s=(args.motor_ms/1000,)*4)
    patch = json.loads(args.patch.read_text(encoding='utf-8-sig')) if args.patch else None
    print(json.dumps(run(model, args.output, args.axis, args.torque, patch, args.seed)))
