"""Summarise sparse marked hand carries. Never sum non-contiguous flow counts."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import median

import numpy as np


def analyse(folder):
    def read(name):
        return [json.loads(line) for line in (folder / name).read_text('utf8').splitlines()]

    ends = {m['step']: m['t'] for m in read('markers.jsonl') if m['event'] == 'finish'}
    rows = read('samples.jsonl')
    if len({r['epoch'] for r in rows if r['t'] > .2}) != 1:
        raise ValueError('Split at connection changes before measuring displacements')

    def series(name):
        return [(s['t'], s['phase'], s['row']['values']) for s in rows
                if s['t'] > .2 and s['row']['name'] == name]

    nav = series('navigation')
    flow = series('flow')
    legs = ('out', 'back', 'out2', 'turn', 'return') if 'return' in ends else ('out', 'yaw', 'short', 'back1', 'back4')
    samples = [v for _, phase, v in flow if phase in legs and .15 <= v['range_m'] <= 1.2]
    health = [v['horizontal_valid'] for _, phase, v in series('navigation_health') if phase in legs]

    def xy(step):
        win = [v for t, _, v in nav if ends[step] - 3 <= t <= ends[step]]
        return tuple(median(v[key] for v in win) for key in ('x_m', 'y_m'))

    pairs = [('lift', 'out')]
    if 'return' in ends:
        pairs += [('out', 'back'), ('lift', 'back'), ('back', 'out2'), ('out2', 'turn'),
                  ('turn', 'return'), ('back', 'return')]
    else:
        pairs += [('out', 'yaw'), ('right', 'back4')]

    return dict(record=folder.name, sha256=hashlib.sha256((folder / 'samples.jsonl').read_bytes()).hexdigest(),
                endpoint_m={a + '_' + b: round(math.dist(xy(a), xy(b)), 4) for a, b in pairs},
                phases=legs, flow_samples=len(samples),
                zero_xy=sum(v['dx'] == v['dy'] == 0 for v in samples),
                bright=sum(v['observation'] >> 6 == 0 for v in samples),
                horizontal_valid=[sum(health), len(health)],
                p05_p50_p95={k: np.percentile([v[k] for v in samples], [5, 50, 95]).round(4).tolist()
                             for k in ('range_m', 'squal', 'shutter')})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    print(json.dumps([analyse(d) for d in parser.parse_args().folders], indent=2))
