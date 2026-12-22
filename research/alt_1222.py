"""Reproduce the ALT analysis of 20261222T073926Z. See docs/16, section 16.8."""
import argparse
import json
from itertools import product
from pathlib import Path

import numpy as np

from .flight_1222 import decode, fit


def samples(rows, group, start, end, *names):
    return np.array([[r["sample_ms"]*.001, *(r["values"][key] for key in names)]
                     for r in rows if r["group"] == group
                     and start*1000 <= r["sample_ms"] <= end*1000], dtype=float)


def window(rows, start, end):
    def pair(group, x, y):
        return samples(rows, group, start, end, x, y)

    def diagonal(signal):
        return signal[:, 0], (signal[:, 1]-signal[:, 2])*.5

    # The raw QMI axes are swapped by main.c and divided by 16.
    # Remove the DC offset of each raw gyro using the pre-launch stationary samples.
    raw = pair(34, "gy", "gx")
    still = samples(rows, 34, 27, 29.7, "gy", "gx")
    raw[:, 1:] = (raw[:, 1:] - still[:, 1:].mean(axis=0))/16
    gyro = np.vstack([raw, pair(33, "gx_dps", "gy_dps"), pair(47, "gx_dps", "gy_dps"),
                      pair(40, "roll_actual", "pitch_actual")])
    angles = np.vstack([pair(33, "roll_deg", "pitch_deg"), pair(44, "roll_actual", "pitch_actual")])
    target = np.vstack([pair(33, "roll_target_deg", "pitch_target_deg"),
                        pair(44, "roll_target", "pitch_target")])
    effort = np.vstack([pair(g, "roll_output", "pitch_output") for g in (37, 40)])
    t, y = diagonal(gyro)
    freq = np.arange(.6, 10, .002)
    scores = np.array([fit(t, y, f)[1] for f in freq])
    f = freq[scores.argmax()]
    g, score = fit(t, y, f)
    a, angle_r2 = fit(*diagonal(angles), f)
    u, output_r2 = fit(*diagonal(effort), f)
    return dict(seconds=[start, end], n_gyro=len(t), n_angles=len(target),
                hz=f, fit_r2=score, best_5hz_r2=scores[(freq>=4.5)&(freq<=5.5)].max(),
                diagonal_dps=abs(g), angle_deg=abs(a), angle_r2=angle_r2,
                angle_lag_deg=np.angle(g/a, deg=True), ratio_hz=abs(g/a)/(2*np.pi),
                largest_target_deg=abs(target[:, 1:]).max(),
                effort_pct=abs(u), output_r2=output_r2, rate_lag_deg=np.angle(u/g, deg=True),
                effective_acceleration_per_pct=abs(g/u)*2*np.pi*f)


def margins():
    # Sensitivity study only. The samples cannot identify the full plant.
    cases = list(product([330, 450, 650], [55, 85, 115], [2, 6]))
    cases += list(product([1200, 1420], [25, 55, 70], [2, 6]))
    cases.append((450, 85, 4))
    b, tau, delay = np.array(cases).T[:, :, None]
    dt = .002
    f = np.geomspace(.05, 245, 4000)
    s = 2j*np.pi*f
    z = np.exp(-s*dt)
    alpha = dt/(dt+1/(2*np.pi*20))
    diff = alpha*(1-z)/(dt*(1-(1-alpha)*z))
    outer = 1+3*np.exp(-s*.002)/s
    plant = b*np.exp(-s*(delay*.001+dt/2))/((s+.4)*(1+s*tau*.001))

    def evaluate(ki):
        loop = plant*((.04+ki*dt/(1-z))*outer+.0016*diff)
        mag = abs(loop)
        i, j = np.where((mag[:, :-1] >= 1) & (mag[:, 1:] < 1))
        if len(set(i)) != len(cases):
            raise ValueError("Missing crossover")
        frac = np.log(mag[i, j])/np.log(mag[i, j]/mag[i, j+1])
        phase = np.rad2deg(np.unwrap(np.angle(loop), axis=1))
        phase -= np.where(phase[:, 0] > 0, 360, 0)[:, None]
        pm = 180+phase[i, j]+frac*(phase[i, j+1]-phase[i, j])
        return dict(ki=ki, minimum_pm=pm.min(), nominal_pm=pm[-1],
                    nominal_hz=f[j[-1]]*(f[j[-1]+1]/f[j[-1]])**frac[-1],
                    peak_sensitivity=np.max(1/abs(1+loop)))

    profiles = [evaluate(k/100) for k in range(1, 61)]
    # Retain the largest steady Ki meeting both engineering constraints.
    return dict(count=len(cases), previous=profiles[-1],
                selected=max((p for p in profiles if p["minimum_pm"] >= 30 and
                              p["peak_sensitivity"] <= 3), key=lambda p: p["ki"]))


def report(path):
    rows = decode(path)[2]
    nav = samples(rows, 35, 31.9, 33.78, "x_m", "y_m")
    rc = samples(rows, 60, 31.4, 96.5, "effective_mode", "rh", "rv")
    rate = samples(rows, 40, 31.4, 96.5, "roll_actual", "pitch_actual")
    flow = samples(rows, 51, 31.4, 96.5, "fused_flow", "window_end_age_ms")
    gap = flow[np.nanargmax(flow[:, 2])]
    if not np.all(rc[:, 1] == 1) or not len(nav):
        raise ValueError("Expected third session of 20261222T073926Z")
    return dict(file=path.name, rate_corr=np.corrcoef(rate[:, 1:].T)[0, 1],
                max_gap_sample=gap.tolist(), drift_times=nav[[0, -1], 0].tolist(),
                estimated_delta_xy_m=(nav[-1, 1:]-nav[0, 1:]).tolist(),
                launch_sticks=rc[rc[:, 0]<33.78].tolist(),
                windows=[window(rows, a, b) for a, b in [(50, 55), (60, 65.5), (91, 96.5)]],
                hypothetical=margins())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = json.dumps(report(args.recording), indent=2, allow_nan=False)
    args.output.write_text(result, encoding="utf-8")
    print(result)
