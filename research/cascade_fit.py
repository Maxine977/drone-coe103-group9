"""Fit local first-order closed-loop bandwidths from contiguous powered telemetry."""
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from .flight_1222 import decode


def windows(session, result):
    # delta y = b * integral(command - y) + constant drift * dt.
    # Independent fit per powered segment; do not connect reboots or gaps.
    last = {}
    series = defaultdict(list)
    running = False
    previous = 0
    def finish():
        for axis, rows in series.items():
            a = np.asarray(rows)
            if len(a) < 25:
                continue
            x, dt, y = a.T
            design = np.column_stack((x, dt))
            if np.linalg.matrix_rank(design) < 2:
                continue
            b, bias = np.linalg.lstsq(design, y, rcond=None)[0]
            residual = y-design @ [b, bias]
            total = np.sum((y-dt*np.sum(dt*y)/np.sum(dt*dt))**2)
            if total > 0 and b > 0:
                result[axis].append((float(b), float(1-residual@residual/total), len(a)))
        series.clear()
        last.clear()
    for row in session:
        t, g, v = row['sample_ms']*.001, row['group'], row['values']
        if t < previous-1.5:
            finish()
            running = False
        previous = t
        if g == 32:
            active = v['run_state'] == 2 and v['mission_state'] not in (4, 6)
            if running and not active:
                finish()
            running = active
            status_t = t
        if not running or t-status_t > 2.5:
            continue
        if g == 33:
            channels = [(a, v[a+'_target_deg'], v[a+'_deg']) for a in ('roll','pitch','yaw')]
        elif 53 <= g <= 55:
            channels = [('scope_'+('roll','pitch','yaw')[g-53], v['target'], v['actual'])]
        elif g in (40,41):
            axes = ('roll','pitch','yaw') if g==40 else ('forward','right','climb')
            channels = [(('rate_' if g==40 else 'speed_')+a,v[a+'_target'],v[a+'_actual']) for a in axes]
        else:
            continue
        for a,u,y in channels:
            if u is None or y is None:
                last.pop(a,None)
                continue
            prev = last.get(a)
            last[a] = (t,u,y)
            if prev is None:
                continue
            dt = t-prev[0]
            if not .00199 <= dt <= (.04 if g in (40,53,54,55) else .25):
                continue
            if a == 'yaw' and (abs(y-prev[2])>180 or abs(u-y)>180 or abs(prev[1]-prev[2])>180):
                continue
            series[a].append((.5*dt*(u-y+prev[1]-prev[2]),dt,y-prev[2]))
    finish()


def main():
    result = defaultdict(list)
    files = Counter()
    for path in sorted(Path('build/recordings').glob('*.jsonl')):
        with path.open(encoding='utf8') as src:
            header = json.loads(src.readline())
        if header.get('simulation'):
            files['simulation'] += 1
            continue
        files['real'] += 1
        for session in decode(path):
            windows(session, result)
    print(dict(files))
    for axis in ('roll','pitch','yaw','rate_roll','rate_pitch','rate_yaw','speed_forward','speed_right','speed_climb','scope_roll','scope_pitch','scope_yaw'):
        rows = result[axis]
        good = [b for b,r,n in rows if r >= .5]
        print(axis, len(rows), len(good), np.round(np.percentile(good,[25,50,75]),3) if good else '-')


if __name__ == '__main__':
    main()
