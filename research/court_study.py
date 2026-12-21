"""Sensitivity of the board's central-ray approximation to off-centre texture."""
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
from sim.court import Court, CourtOptics
from sim.rigid_body import from_euler, matrix


def study(spec, height, seed=9):
    opt = CourtOptics(spec, seed)
    # Place the lens on a transect of a single stripe, away from intersections.
    # Unit climb and unit yaw are separate experiments about the lens centre.
    rows = []
    for yaw in np.radians([0, 30, 60, 90]):
        rot = matrix(from_euler(0, 0, yaw))
        for x in np.linspace(-.4 * height, .4 * height, 81):
            pos = np.array([x, .75, -height])
            jac = opt.refresh(pos, rot)
            if jac is not None:
                climb = np.linalg.norm(jac[:, 2]) * height
                spin = np.linalg.norm(jac[:, 3]) * height
                rows.append([climb, spin])
    if not rows:
        raise ValueError('No trackable points')
    values = np.array(rows)
    return dict(height=height, width=spec.width_m, usable=len(rows),
                climb_rms=float(np.sqrt(np.mean(values[:, 0]**2))),
                yaw_rms=float(np.sqrt(np.mean(values[:, 1]**2))),
                p95=np.percentile(values, 95, axis=0).tolist())


if __name__ == '__main__':
    court = Court(**json.loads(Path('examples/court.json').read_text()))
    for h in (.3, .477, .8, 1.):
        for width in (0., .01):
            print(json.dumps(study(replace(court, width_m=width), h)))
