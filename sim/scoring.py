"""Scoring per proposal sections 7.3-7.4 (Python standard library only).

Positions in meters, times in seconds. The constants are the proposal's initial
discussion values and are pending teacher confirmation.
"""
import csv
import math

SIDE, HEIGHT = 5.0, 0.477                    # square side (m), cruise height 47.7 cm (m)
START = (0.0, 0.0)
NODES = [(SIDE, 0.0), (SIDE, SIDE), (0.0, SIDE), (0.0, 0.0)]   # (x forward, y right)
E0_PATH, E0_XY, E0_H = 0.10, 0.25, 0.15      # full-score error thresholds (m)
W_PATH, W_XY, W_H = 4, 3, 3                  # revised proposal: precision total 10
WINDOW = 1.0                                 # evaluate the last 1 s of each dwell
DWELL_REQUIRED = 2.0                         # continuous dwell; no gap bridging


def load(path):
    try:
        from .assessment import load_csv
    except ImportError:
        from assessment import load_csv
    return load_csv(path)


def segment(j):
    """Segment j runs from the previous node (or the start) to node j."""
    return (START if j == 0 else NODES[j - 1]), NODES[j]


def _lam(p, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    l2 = abx * abx + aby * aby
    lam = ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / l2
    return min(1.0, max(0.0, lam)), math.sqrt(l2)


def seg_dist(p, a, b):
    """Distance from point p to the line segment a-b (formulas 8 and 9)."""
    lam, _ = _lam(p, a, b)
    return math.hypot(p[0] - (a[0] + lam * (b[0] - a[0])), p[1] - (a[1] + lam * (b[1] - a[1])))


def seg_progress(p, a, b):
    lam, length = _lam(p, a, b)
    return lam * length


def p95(values):
    v = sorted(values)
    return v[math.ceil(0.95 * len(v) - 1e-9) - 1]


def s(e, e0):
    """Continuous score ratio: 1 up to e0, 0 at 8 * e0."""
    if e <= e0:
        return 1.0
    return max(0.0, 1.0 - math.log(e / e0) / math.log(8))


def _part(w, c, e, e0):
    return 0.0 if e is None else w * c * s(e, e0)


def evaluate(rows):
    """Legacy diagnostic adapter; formal independent-reference scoring: assessment.py."""
    try:
        from .assessment import evaluate as assess, Conditions
    except ImportError:
        from assessment import evaluate as assess, Conditions
    from statistics import median
    period = median([rows[i]['t']-rows[i-1]['t'] for i in range(1,len(rows))]) if len(rows)>1 else .1
    c=Conditions(nodes=tuple((x,y,HEIGHT) for x,y in NODES),start=START,sample_period_s=period)
    return assess(rows,c)


def self_check():
    """Check the formulas against hand-computed values."""
    return (abs(s(0.2, 0.2) - 1) < 1e-9 and abs(s(0.4, 0.2) - 2 / 3) < 1e-9
            and abs(s(0.8, 0.2) - 1 / 3) < 1e-9 and s(1.6, 0.2) < 1e-9
            and p95(range(1, 21)) == 19 and p95(range(1, 11)) == 10
            and abs(seg_dist((2, 1), (0, 0), (4, 0)) - 1) < 1e-9
            and abs(seg_dist((6, 0), (0, 0), (4, 0)) - 2) < 1e-9)
