"""Paired stick-release trials for manual POS, using one fresh board per process."""
import argparse
from pathlib import Path

import numpy as np

from research.offset_study import Board, DEFAULT_BOARD, RigidBody, Sensors, model


def trial(path, scenario, lift_ms):
    board = Board(path.resolve())
    board.configure(5, .477, patch={114: .02, 115: .003, 117: .02, 118: .003,
                                    21: int(scenario == 'worker')}, width=3.5)
    plant = RigidBody(model('combined' if scenario == 'combined' else 'level'))
    sensors = Sensors(plant.p, 9)
    pwm = np.zeros(4)
    rows = []
    axis = int(scenario == 'right')
    release = lift_ms + 1900
    loss = release - 300 if scenario == 'early' else release
    recovery = release + 450 if scenario == 'recover' else release + 6000
    for ms in range(1, release + 5001):
        if ms % 100 == 0:
            key = 1 if ms == 900 else 4 if ms == 700 else 0
            stick = 80 if release-1600 <= ms < release else 0
            board.lib.Board_Remote(80 if 1000 <= ms < lift_ms else 0,
                                   stick if axis else 0, 0 if axis else stick, key)
        plant.step(pwm)
        missing = scenario != 'healthy' and loss <= ms < recovery
        out = sensors.step(board, plant, ms, 3.9, 8 if missing else 0)
        pwm = out[4:8]
        if ms % 8 == 2 and ms >= loss-100:
            rows.append([ms, board.lib.Board_Mode(), out[30], -out[23] if axis else out[24],
                         plant.velocity[axis], plant.position[axis], out[11+axis],
                         out[0], out[31], -plant.position[2]])
    a = np.array(rows)
    c = a[a[:, 0] >= release]
    z = c[c[:, 0] < release+2000]
    if not np.all((a[:, 1] == 2) & (a[:, 7] == 2) & (a[:, 8] == 1)):
        raise ValueError('Flight left manual POS or lost vertical control')
    print(path.name, scenario, 'prior_fix', int(a[0, 2]), 'height', round(c[0, 9], 3),
          'release', round(c[0, 4], 3), 'max_brake', round(max(z[:, 3]), 3),
          'v+1', round(c[125, 4], 3), 'v+2', round(c[250, 4], 3),
          'max_travel_2s', round(max(z[:, 5])-c[0, 5], 3),
          'min_speed_2s', round(min(z[:, 4]), 3), 'late_tilt', round(max(abs(c[-100:, 3])), 3))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scenario', choices=['level', 'combined', 'right', 'worker', 'early', 'recover', 'healthy'])
    cli.add_argument('--board', type=Path, default=DEFAULT_BOARD)
    cli.add_argument('--lift-ms', type=int, choices=range(4100, 6800, 100), default=5500)
    args = cli.parse_args()
    trial(args.board, args.scenario, args.lift_ms)
