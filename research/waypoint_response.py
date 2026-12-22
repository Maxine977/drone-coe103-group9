"""Compare compiled boards on the same route with a lateral disturbance at first dwell."""
import argparse
import json
from pathlib import Path

import numpy as np
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody


def run(path, pulse, full):
    board = Board(path.resolve())
    board.configure(5, 1, width=3.5)
    plant = RigidBody(Parameters())
    sensors = Sensors(plant.p, 9)
    pwm = np.zeros(4)
    dwell = None
    trace = []
    ends = []
    for ms in range(1, 150001):
        if ms % 50 == 0:
            board.lib.Board_Remote(0, 0, 0, 0)
        torque = np.zeros(3)
        if dwell and 0 <= ms - dwell < 25:
            torque[0] = pulse
        plant.step(pwm, torque=torque)
        out = sensors.step(board, plant, ms, plant.p.nominal_voltage)
        if ms == 2000:
            if board.lib.Board_Command(1) or board.lib.Board_Command(2):
                raise RuntimeError("arm or start failed")
        pwm = out[4:8]
        if out[1] == 3 and dwell is None:
            dwell = ms
        if dwell and ms % 8 == 0:
            trace.append([(ms-dwell)/1000, *plant.position[:2], out[23]-np.degrees(out[14])])
        if int(out[3]) > len(ends):
            ends.append([ms, *plant.position[:2].round(4)])
        if ms > 2100 and (out[0] == 0 or len(ends) == 4 or
                          (not full and dwell and ms >= dwell + 2000)):
            break
    if not trace:
        raise RuntimeError(f"No dwell, state {out[:4]} reason {out[32]}")
    t, x, y, roll = np.array(trace).T
    win = (t >= .5) & (t < 2)
    if not np.any(win):
        raise RuntimeError("short dwell trace")
    return dict(pulse_nm=pulse, first_dwell_ms=dwell, end_ms=ms, ends=ends,
                reason=int(out[32]), roll_tail_rms_deg=np.sqrt(np.mean(roll[win]**2)),
                dwell_peak_cm=100*np.max(np.hypot(x[win]-5, y[win])),
                dwell_rms_cm=100*np.sqrt(np.mean((x[win]-5)**2+y[win]**2)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("--pulse", type=float, default=.002)
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    print(json.dumps(run(args.board, args.pulse, args.full)))
