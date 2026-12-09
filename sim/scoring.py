"""Scoring per proposal sections 7.3-7.4 (Python standard library only).

Positions in meters, times in seconds. The constants are the proposal's initial
discussion values and are pending teacher confirmation.
"""
import csv
import math

SIDE, HEIGHT = 5.0, 0.477                    # square side (m), cruise height 47.7 cm (m)
START = (0.0, 0.0)
NODES = [(SIDE, 0.0), (SIDE, SIDE), (0.0, SIDE), (0.0, 0.0)]   # (x forward, y right)
E0_PATH, E0_XY, E0_H = 0.20, 0.40, 0.15      # full-score error thresholds (m)
W_PATH, W_XY, W_H = 6, 5, 4                  # precision weights, 15 in total
WINDOW = 1.0                                 # evaluate the last 1 s of each dwell
DWELL_REQUIRED, TOL = 2.0, 0.15              # dwell length; tolerance of one log sample


def load(path):
    rows = []
    with open(path, newline="", encoding="utf-8-sig") as f:    # utf-8-sig also accepts files saved with a BOM (Excel)
        for r in csv.DictReader(f):
            rows.append({"t": float(r["t"]), "state": r["state"], "wp": int(r["wp"]),
                         "x": float(r["x"]), "y": float(r["y"]), "z": float(r["z"])})
    if not rows:
        raise ValueError("CSV has no data rows")
    return rows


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
    # Path error: RMS distance to the CURRENT segment during cruise (TRACK rows).
    d2 = [seg_dist((r["x"], r["y"]), *segment(r["wp"])) ** 2
          for r in rows if r["state"] == "TRACK" and 0 <= r["wp"] < 4]
    e_path = math.sqrt(sum(d2) / len(d2)) if d2 else None

    # Node errors: last 1 s of each completed dwell.
    nodes = []
    for j, (nx, ny) in enumerate(NODES):
        dw = [r for r in rows if r["state"] == "DWELL" and r["wp"] == j]
        valid = bool(dw) and dw[-1]["t"] - dw[0]["t"] >= DWELL_REQUIRED - TOL
        info = {"index": j + 1, "target": (nx, ny), "valid": valid}
        if valid:
            win = [r for r in dw if r["t"] >= dw[-1]["t"] - WINDOW + 1e-6]
            exy = [math.hypot(r["x"] - nx, r["y"] - ny) for r in win]
            eh = [abs(r["z"] - HEIGHT) for r in win]
            info.update(n=len(win),
                        xy_p95=p95(exy), xy_mean=sum(exy) / len(exy), xy_max=max(exy),
                        h_p95=p95(eh), h_mean=sum(eh) / len(eh), h_max=max(eh))
        nodes.append(info)
    good = [n for n in nodes if n["valid"]]
    e_xy = max(n["xy_p95"] for n in good) if good else None
    e_h = max(n["h_p95"] for n in good) if good else None

    # Completion ratios: distance progress along each segment, and valid node count.
    max_wp = max((r["wp"] for r in rows if r["state"] in ("TRACK", "DWELL", "LAND", "DONE")),
                 default=-1)
    total_len = done_len = 0.0
    for j in range(4):
        a, b = segment(j)
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if j < max_wp:
            prog = length
        elif j == max_wp:
            prog = max((seg_progress((r["x"], r["y"]), a, b) for r in rows
                        if r["wp"] == j and r["state"] in ("TRACK", "DWELL")), default=0.0)
        else:
            prog = 0.0
        total_len += length
        done_len += prog
    c_l, c_n = done_len / total_len, len(good) / 4.0

    sp = _part(W_PATH, c_l, e_path, E0_PATH)
    sx = _part(W_XY, c_n, e_xy, E0_XY)
    sh = _part(W_H, c_n, e_h, E0_H)
    return {"e_path": e_path, "e_xy": e_xy, "e_h": e_h, "nodes": nodes, "c_l": c_l, "c_n": c_n,
            "score_path": sp, "score_xy": sx, "score_h": sh, "total": sp + sx + sh}


def self_check():
    """Check the formulas against hand-computed values."""
    return (abs(s(0.2, 0.2) - 1) < 1e-9 and abs(s(0.4, 0.2) - 2 / 3) < 1e-9
            and abs(s(0.8, 0.2) - 1 / 3) < 1e-9 and s(1.6, 0.2) < 1e-9
            and p95(range(1, 21)) == 19 and p95(range(1, 11)) == 10
            and abs(seg_dist((2, 1), (0, 0), (4, 0)) - 1) < 1e-9
            and abs(seg_dist((6, 0), (0, 0), (4, 0)) - 2) < 1e-9)
