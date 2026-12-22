"""Run a full board mission with a repeatable forward disturbance at first dwell."""
import argparse
import json
from pathlib import Path

import numpy as np
from sim.physics import Board, Sensors
from sim.rigid_body import Parameters, RigidBody


def run(binary, acceleration, lateral=False, first_only=False, second_approach=False):
    board = Board(binary.resolve())
    board.configure(5, 1, width=3.5)
    plant = RigidBody(Parameters())
    sensors = Sensors(plant.p, 9)
    pwm = np.zeros(4)
    dwell = stopped = brake_ms = None
    peak_x = peak_speed = outward = reverse_speed = 0.
    start_x = 0.
    peak_lateral = 0.
    settled_ms = None
    last_direction = reversals = stable_ticks = 0
    second_push = second_dwell = approach_speed = None
    crossing_speed = None
    second_peak = 0.
    for ms in range(1, 150001):
        if ms % 50 == 0:
            board.lib.Board_Remote(0, 0, 0, 0)
        elapsed = ms - dwell if dwell is not None else -1
        if second_approach and second_push is None and dwell is not None and plant.position[1] >= 3.15:
            second_push = ms
            approach_speed = plant.velocity[1]
        push_time = ms - second_push if second_push is not None else -1
        active = 0 <= push_time < 200 if second_approach else 0 < elapsed <= 200
        force_x = plant.p.mass_kg * acceleration if active else 0.
        plant.step(pwm, force=(0., force_x, 0.) if lateral or second_approach else (force_x, 0., 0.))
        out = sensors.step(board, plant, ms, plant.p.nominal_voltage)
        if ms == 2000 and (board.lib.Board_Command(1) or board.lib.Board_Command(2)):
            raise RuntimeError("board rejected mission start")
        pwm = out[4:8]
        if out[3] == 1 and out[1] in (2, 3):
            second_peak = max(second_peak, plant.position[1] - 3.5)
            if plant.position[1] >= 3.5 and crossing_speed is None:
                crossing_speed = plant.velocity[1]
            if out[1] == 3 and second_dwell is None:
                second_dwell = ms
        if dwell is None and out[1] == 3:
            dwell = ms
            start_x = plant.position[0]
        if lateral and dwell is not None and out[1] == 3 and out[3] == 0:
            y, vy = plant.position[1], plant.velocity[1]
            peak_lateral = max(peak_lateral, abs(y))
            if abs(vy) > .02:
                direction = 1 if vy > 0 else -1
                reversals += int(last_direction == -direction)
                last_direction = direction
            if elapsed > 200:
                stable_ticks = stable_ticks + 1 if abs(y)<.04 and abs(vy)<.08 else 0
                if stable_ticks >= 200 and settled_ms is None:
                    settled_ms = elapsed - 200
        if 0 < elapsed <= 2000:
            peak_x = max(peak_x, plant.position[0] - 5.)
            peak_speed = max(peak_speed, plant.velocity[0])
            outward = max(outward, plant.position[0] - start_x)
            reverse_speed = max(reverse_speed, -plant.velocity[0])
            if elapsed >= 200 and brake_ms is None and plant.velocity[0] <= .08:
                brake_ms = elapsed - 200
        if first_only and out[3] >= 1:
            break
        if ms > 2100 and out[0] == 0:
            stopped = ms
            break
    return dict(acceleration_mps2=acceleration, completed=int(out[3]), reason=int(out[32]),
                stop_ms=stopped, first_dwell_ms=dwell, brake_to_8cms_ms=brake_ms,
                peak_overshoot_cm=100*peak_x, peak_forward_mps=peak_speed,
                outward_cm=100*outward, reverse_mps=reverse_speed,
                lateral_peak_cm=100*peak_lateral, lateral_reversals=reversals,
                lateral_settled_ms=settled_ms, second_push_ms=second_push,
                second_overshoot_cm=100*second_peak, second_crossing_mps=crossing_speed,
                second_dwell_ms=second_dwell, speed_at_35cm_mps=approach_speed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("--acceleration", type=float, default=1.)
    parser.add_argument("--lateral", action="store_true")
    parser.add_argument("--first-only", action="store_true")
    parser.add_argument("--second-approach", action="store_true")
    args = parser.parse_args()
    print(json.dumps(run(args.board, args.acceleration, args.lateral, args.first_only, args.second_approach)))
