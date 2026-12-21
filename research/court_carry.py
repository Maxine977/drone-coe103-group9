"""Prescribed lift, 1.2 m hand carry and turn with the real stopped board loop."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from sim.court import Court
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody, from_euler, matrix


def move(t, start, duration, length):
    # Quintic with continuous velocity and acceleration at both ends.
    u = min(1., max(0., (t - start) / duration))
    return length * np.array([u**3 * (10 - 15*u + 6*u*u),
                              30*u*u*(1-u)**2 / duration,
                              60*u*(1-u)*(1-2*u) / duration**2])


def run(board, spec, seed, delay):
    body = RigidBody(Parameters(flow_delay_ms=delay))
    sensors = Sensors(body.p, seed, spec)
    errors = []
    for tick in range(1, 23001):
        t = tick / 1000
        h, up, az = move(t, 2, 1.6, .55)
        x, vx, ax = move(t, 5, 5, 1.2) - move(t, 16, 5, 1.2)
        yaw, w, dw = move(t, 11, 3, math.pi)
        body.q = from_euler(0, 0, yaw)
        body.omega[2], body.alpha[2] = w, dw
        # Specify the IMU path, not the CG. The camera sweeps about the IMU.
        rot = matrix(body.q)
        arm = rot @ body.imu
        tangent = np.array([-arm[1], arm[0], 0.])
        body.position = np.array([x, 0., -.262-h]) - arm
        body.velocity = np.array([vx, 0., -up]) - w * tangent
        body.acceleration = np.array([ax, 0., -az]) - dw * tangent + w*w * arm
        out = sensors.step(board, body, tick, body.p.nominal_voltage)
        if tick % 8 == 0:
            errors.append([t, float(out[8])-x, float(out[9]), out[30]])
    data = np.asarray(errors)

    def at(end):
        mask = (data[:, 0] > end - .5) & (data[:, 0] <= end)
        return np.median(data[mask, 1:3], axis=0)

    a, b, c, d, e = map(at, [2, 5, 11, 16, 23])
    return dict(board_sha256=hashlib.sha256(board.path.read_bytes()).hexdigest(),
                seed=seed, delay_ms=delay, width_m=spec.width_m, origin_m=spec.origin_m,
                valid_fraction=data[data[:, 0] >= 2, 3].mean(),
                error_cm={name: round(float(np.linalg.norm(diff))*100, 3) for name, diff in
                          zip(('lift', 'out', 'turn', 'back', 'closure'), (b-a, c-b, d-c, e-d, e-b))})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--board', type=Path, help='Prior host board library for comparison')
    p.add_argument('--seed', type=int, default=9)
    p.add_argument('--delay', type=int, default=48)
    p.add_argument('--offset', type=float, default=.08)
    p.add_argument('--width', type=float, default=.01)
    args = p.parse_args()
    board = Board(args.board.resolve() if args.board else None)
    spec = Court(width_m=args.width, origin_m=(.6, args.offset))
    print(json.dumps(run(board, spec, args.seed, args.delay)))
