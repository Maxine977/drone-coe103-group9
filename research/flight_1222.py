"""Reproduce the 22 Dec flight fits and conditional rate-loop margins with NumPy."""
import argparse
import json
from itertools import product
from pathlib import Path

import numpy as np

from groundstation.protocol import StreamDecoder, USB_V2, TELEMETRY, STREAM
from groundstation.telemetry import unpack
from sim.rigid_body import Parameters


def decode(path):
    sessions = []
    with path.open(encoding="utf-8") as source:
        header = json.loads(next(source))
        decoder = None
        for line in source:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                break  # live recording
            if row.get("event") == "transport_reset":
                decoder = None
            if row.get("direction") != "rx":
                continue
            if decoder is None:
                decoder = StreamDecoder(radio=USB_V2 if header.get("profile") == USB_V2 else None)
                sessions.append([])
            for frame in decoder.feed(bytes.fromhex(row["hex"])):
                if frame.kind in (TELEMETRY, STREAM):
                    sessions[-1].extend(unpack(frame))
    return [s for s in sessions if s]


def fit(t, y, f):
    x = 2*np.pi*f*t
    m = np.column_stack((np.ones_like(t), t-t.mean(), np.cos(x), np.sin(x)))
    c = np.linalg.lstsq(m, y, rcond=None)[0]
    return c[2]-1j*c[3], 1-np.var(y-m@c)/np.var(y)


def segment(rows, start, end):
    def samples(group):
        return [(r["sample_ms"]*.001, r["values"]) for r in rows
                if r["group"] == group and start*1000 <= r["sample_ms"] <= end*1000]
    attitude = samples(33)
    t = np.array([a for a, _ in attitude])
    nav = samples(35)
    target = samples(41)
    if len(t) < 12 or not nav or not target:
        raise ValueError("Expected 20261222T064305Z overview recording")
    result = dict(start=start, end=end, n=len(t), target_samples=len(target),
                  max_target_mps=max(abs(d[k]) for _, d in target for k in ("forward_target", "right_target")),
                  delta_xy_m=[nav[-1][1][k]-nav[0][1][k] for k in ("x_m", "y_m")])
    for axis, gyro in (("roll", "gx"), ("pitch", "gy")):
        y, z, u = [np.array([v[key] for _, v in attitude])
                   for key in (axis+"_deg", gyro+"_dps", axis+"_target_deg")]
        def peak(lo, hi):
            f = max(np.arange(lo, hi, .01), key=lambda h: fit(t, z, h)[1])
            c, _ = fit(t, y, f)
            g, r2 = fit(t, z, f)
            h, _ = fit(t, u, f)
            return dict(hz=f, gyro_fit=r2, gyro_dps=abs(g), angle_deg=abs(c),
                        target_deg=abs(h), phase_deg=np.angle(g/c, deg=True),
                        amplitude_ratio_hz=abs(g/c)/(2*np.pi))
        result[axis] = dict(observed_band=peak(4.5, 5.6), low_alias=peak(.5, 2), high_alias=peak(6.5, 19))
    return result


def grid(hover):
    # Crossover approximation. Motor lag and gyro delay are sensitivity
    # scenarios. The multiplexed flight log does not identify either.
    p = Parameters()
    dt = .002
    f = np.geomspace(.1, 245, 1800)
    tau, delay, duty = np.array(list(product([.025, .055, .070], [.002, .004, .006], hover))).T[:, :, None]
    inertia = p.inertia_kg_m2[0][0]
    b = np.rad2deg(2*abs(p.rotor_positions_m[0][1])*p.mass_kg*9.80665 /
                   (inertia*(duty-100*p.duty_deadband[0])))
    s = 2j*np.pi*f
    z = np.exp(-s*dt)
    plant = b*np.exp(-s*(delay+dt/2))/((s+p.angular_drag_nms[0]/inertia)*(1+s*tau))
    alpha = dt/(dt+1/(2*np.pi*20))
    outer = 1+3*np.exp(-s*.002)/s
    d_path = alpha*(1-z)/(dt*(1-(1-alpha)*z))

    def evaluate(kp, ki, kd):
        loop = plant*((kp+ki*dt/(1-z))*outer+kd*d_path)
        mag = np.abs(loop)
        phase = np.rad2deg(np.unwrap(np.angle(loop), axis=1))
        phase -= np.where(phase[:, 0] > 0, 360, 0)[:, None]
        i, j = np.where((mag[:, :-1] >= 1) & (mag[:, 1:] < 1))
        if len(set(i)) != len(duty):
            raise ValueError("Frequency grid misses a crossover")
        frac = np.log(mag[i, j]) / np.log(mag[i, j]/mag[i, j+1])
        pm = 180+phase[i, j]+frac*(phase[i, j+1]-phase[i, j])
        return dict(pid=[kp, ki, kd], min_pm_deg=pm.min(), max_pm_deg=pm.max(),
                    peak_sensitivity=np.max(1/np.abs(1+loop)), min_cross_hz=f[j].min(),
                    max_cross_hz=f[j+1].max())

    candidates = [evaluate(kp, ki, kd/10000) for kp, ki, kd in
                  product([.03, .035, .04, .045, .05], [.4, .5, .6, .7], range(10, 20))]
    # Explicit engineering tradeoff. Keep the fastest bias rejection among
    # profiles with >= 34 degrees and >= 4.4 Hz at every sampled corner.
    feasible = [r for r in candidates if r["min_pm_deg"] >= 34 and r["min_cross_hz"] >= 4.4]
    return dict(cases=len(duty), profiles=len(candidates), old_boost=evaluate(.15, 1.3, 0),
                old_base=evaluate(.15, .1, 0),
                chosen=max(feasible, key=lambda r: (r["pid"][1], r["min_pm_deg"])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sessions = decode(args.recording)
    values = [r["values"] for rows in sessions[:3] for r in rows if r["group"] == 41]
    u = [v["climb_output"] for v in values if abs(v["climb_actual"]) < .08
         and abs(v["climb_target"]) < .05 and v["climb_output"] > 50
         and abs(v["right_actual"])+abs(v["forward_actual"]) > 0]
    hover = np.percentile(u, [5, 50, 95])
    report = dict(file=args.recording.name, hover_count=len(u), hover_percent=hover.tolist(),
                  pos=[segment(sessions[0], a, b) for a, b in [(77, 84.65), (125.9, 131.6)]],
                  model="hypothetical linearized roll/pitch, delay sweep", margins=grid(hover))
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(report["margins"])


if __name__ == "__main__":
    main()
