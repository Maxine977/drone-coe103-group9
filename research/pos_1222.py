"""Disturb manual POS after lift under identical mechanical and sensor bias."""
import argparse
from pathlib import Path

import numpy as np

from .offset_study import Board, DEFAULT_BOARD, RigidBody, Sensors, model


def run(path):
    plant = RigidBody(model("combined"))
    board = Board(path.resolve())
    board.configure(5, .477, patch={114: .02, 115: .003, 117: .02, 118: .003}, width=3.5)
    sensors = Sensors(plant.p, 9)
    pwm = np.zeros(4)
    rows = []
    for ms in range(1, 20001):
        if ms % 100 == 0:
            key = 4 if ms == 700 else int(ms == 900)
            board.lib.Board_Remote(68 if 1000 <= ms < 2600 else 0, 0, 0, key)
        # A half-second push affects the IMU and the camera consistently.
        force = (.033, -.022, 0) if 6000 <= ms < 6500 else (0, 0, 0)
        plant.step(pwm, force=force)
        out = sensors.step(board, plant, ms, 3.9)
        pwm = out[4:8]
        if ms % 8 == 0 and ms > 1000:
            rows.append([ms, *plant.position[:2], *out[8:10], *plant.velocity[:2],
                         *out[23:25], board.lib.Board_Mode(), out[30], out[0], out[10]])
    a = np.array(rows)
    valid = np.flatnonzero((a[:, 10] > 0) & (a[:, 9] == 2) & (a[:, 12] >= .15))
    print("mode, valid, run", np.unique(a[:, 9:12], axis=0, return_counts=True))
    assert len(valid) and np.all(a[valid[0]:, 9] == 2) and np.all(a[:, 11] == 2)
    # Use the first valid XY above 15 cm as a common measurement convention.
    print(path.name, "first XY", a[valid[0], 0], "valid fraction", a[valid[0]:, 10].mean())
    for section in (a[:, 0] < 6000, a[:, 0] >= 6000, a[:, 0] > 18000):
        dist = [np.linalg.norm(a[section, i:i+2] - a[valid[0], i:i+2], axis=1)
                for i in (1, 3)]
        print("t, peak/end true, peak/end estimated, peak speed, max tilt target",
              np.round([a[section, 0][-1]/1000, *(v for d in dist for v in (d.max(), d[-1])),
                        np.linalg.norm(a[section, 5:7], axis=1).max(), abs(a[section, 7:9]).max()], 4))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("board", type=Path, nargs="?", default=DEFAULT_BOARD)
    run(cli.parse_args().board)
