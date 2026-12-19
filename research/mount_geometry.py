"""Reproduce the 2026-12-19 photo estimates, in the displayed pixel coordinates.

Points are hand picks, not camera calibration. The four holes define a common
plane. The board arrow points up in all three plan views. Output axes are FRD.
"""
import json
import math
import numpy as np


TOP = [(754, 588), (969, 584), (758, 799), (975, 796)]
CLOSE = [(756, 1630), (1806, 1620), (750, 2685), (1820, 2672)]
BOTTOM = [(537, 310), (1122, 329), (544, 888), (1152, 877)]
ROTORS = [(634, 462), (1085, 457), (636, 915), (1108, 910)]


def rectify(holes, bottom=False):
    """Map a plane to units of one mounting pitch. Underside reverses right."""
    rows, rhs = [], []
    for (x, y), (f, r) in zip(holes, [(1, -1), (1, 1), (-1, -1), (-1, 1)]):
        f, r = f / 2, r / (-2 if bottom else 2)
        rows.extend([[x, y, 1, 0, 0, 0, -f*x, -f*y], [0, 0, 0, x, y, 1, -r*x, -r*y]])
        rhs.extend([f, r])
    return np.r_[np.linalg.solve(rows, rhs), 1].reshape(3, 3)


def project(matrix, point):
    q = matrix @ np.r_[point, 1]
    return q[:2] / q[2]


def estimate():
    board, top, bottom = rectify(CLOSE), rectify(TOP), rectify(BOTTOM, True)
    # Rear six-pin row: first to last pin, five nominal 2.54 mm intervals.
    pin_span = project(board, (1510, 2634)) - project(board, (1053, 2640))
    pitch = 5 * 2.54 / np.linalg.norm(pin_span)
    scale = (1344 - 325) / 150  # ruler on the table, below the PCB
    imu = project(board, (1401, 2150))
    lens = project(bottom, (920, 938))
    tof = project(bottom, (778, 953))
    motors = np.array([project(top, pt) for pt in ROTORS]) * pitch
    # Side view: 7,6,5,4,3 cm. Compare ruler scale with the near standoffs.
    ruler = np.polyfit([70, 60, 50, 40, 30], [62, 342, 623, 904, 1183], 1)[0]
    pillars = (2180 - 1380) / pitch
    dz = 1808 - 1477  # exposed bottom of lens and inferred IMU package plane
    vertical = [dz / abs(ruler), dz / pillars]
    return dict(mount_pitch_mm=pitch, table_px_mm=scale, apparent_pitch_mm=215/scale,
                motor_pitch_mm=np.mean(np.abs(motors), axis=0)*2,
                imu_in_top_px=project(np.linalg.inv(top), imu),
                imu_fr_mm=imu*pitch, lens_fr_mm=lens*pitch, tof_fr_mm=tof*pitch,
                imu_to_lens_frd_mm=np.r_[(lens-imu)*pitch, np.mean(vertical)],
                side_depth_estimates_mm=vertical,
                ruler_tilt_effect_mm=abs(vertical[0])*(1-math.cos(math.radians(3))))


if __name__ == '__main__':
    print(json.dumps(estimate(), default=lambda value: value.tolist(), indent=2))
