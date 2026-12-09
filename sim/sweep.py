"""Run sim.exe under several optical-flow error settings and score each run.

Usage: python sweep.py            (needs sim.exe built by build.bat; standard library only)
Each case runs with 3 random seeds; the table shows the mean, like the proposal's
"three attempts averaged". Per-run CSVs go to results/.
"""
import os
import subprocess
import sys

import scoring as sc

HERE = os.path.dirname(os.path.abspath(__file__))
SEEDS = (1, 2, 3)
# name, scale error, noise (m/s), bias drift strength  (all assumed values, not measured)
CASES = [
    ("ideal flow",            0.00, 0.00, 0.000),
    ("scale error 3%",        0.03, 0.00, 0.000),
    ("noise 0.02 m/s",        0.00, 0.02, 0.000),
    ("drift 0.001",           0.00, 0.00, 0.001),
    ("drift 0.003",           0.00, 0.00, 0.003),
    ("drift 0.01",            0.00, 0.00, 0.010),
    ("all three combined",    0.03, 0.02, 0.010),
    ("combined, 2x larger",   0.06, 0.04, 0.020),
]


def run_case(idx, scale, noise, drift, seed, out_dir):
    path = os.path.join(out_dir, f"case{idx}_seed{seed}.csv")
    r = subprocess.run([os.path.join(HERE, "sim.exe"), path, str(scale), str(noise), str(drift), str(seed)],
                       capture_output=True, text=True, cwd=HERE)
    if r.returncode not in (0, 2):
        raise RuntimeError(f"sim.exe failed ({r.returncode}): {r.stdout[-200:]}")
    rows = sc.load(path)
    res = sc.evaluate(rows)
    done = rows[-1]["state"] == "DONE"
    return res, done


def mean(v):
    v = [x for x in v if x is not None]
    return sum(v) / len(v) if v else None


def f(v, nd=3):
    return "  -  " if v is None else f"{v:.{nd}f}"


def main():
    if not os.path.exists(os.path.join(HERE, "sim.exe")):
        print("sim.exe not found, run build.bat first")
        return 1
    out_dir = os.path.join(HERE, "results")
    os.makedirs(out_dir, exist_ok=True)
    print(f"{'case':<22}{'done':>5}{'path RMS':>10}{'node xy':>9}{'node h':>8}{'score/15':>10}{'worst':>7}")
    for i, (name, scale, noise, drift) in enumerate(CASES):
        runs = [run_case(i, scale, noise, drift, s, out_dir) for s in SEEDS]
        res = [r for r, _ in runs]
        done = sum(1 for _, d in runs if d)
        tot = [r["total"] for r in res]
        print(f"{name:<22}{done:>3}/3{f(mean([r['e_path'] for r in res])):>10}"
              f"{f(mean([r['e_xy'] for r in res])):>9}{f(mean([r['e_h'] for r in res])):>8}"
              f"{mean(tot):>10.2f}{min(tot):>7.2f}")
    print("units: m for errors. node xy / node h = worst node's P95, averaged over 3 seeds.")
    print("worst = lowest score among the 3 seeds.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
