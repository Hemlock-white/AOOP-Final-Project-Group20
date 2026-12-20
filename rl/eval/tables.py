#!/usr/bin/env python3
"""Markdown tables from the Gazebo comparison logs (nav_compare.py jsonl files).
usage: tables.py label=file.jsonl [label=file.jsonl ...]
"""
import json
import sys

import numpy as np


def load(path):
    return [json.loads(l) for l in open(path) if l.strip()]


def main():
    runs = [(a.split('=', 1)[0], load(a.split('=', 1)[1])) for a in sys.argv[1:]]
    print('| method | n | success (method done, < 0.30 m) | ended < 0.30 m | timeout | aborted | contact (clearance < 0.27 m) '
          '| mean time, successes [s] | mean path, successes [m] | path / straight | min clearance [m] |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for label, rs in runs:
        s = [r for r in rs if r['success']]
        f = lambda k: np.mean([r[k] for r in s]) if s else float('nan')
        ratio = np.mean([r['path'] / r['straight'] for r in s]) if s else float('nan')
        print('| %s | %d | %d | %d | %d | %d | %d | %.0f | %.2f | %.2f | %.2f |' % (
            label, len(rs), len(s), sum(r['final_dist'] < 0.30 for r in rs),
            sum(r['status'] == 'timeout' for r in rs), sum(r['status'] == 'aborted' for r in rs),
            sum(r['contact'] for r in rs), f('time'), f('path'), ratio, min(r['min_clearance'] for r in rs)))
    print()
    ids = sorted({r['id'] for _, rs in runs for r in rs})
    print('| task | straight [m] | line clear | ' + ' | '.join(l for l, _ in runs) + ' |')
    print('|---|---|---|' + '---|' * len(runs))
    for i in ids:
        row = []
        t = None
        for _, rs in runs:
            r = next((x for x in rs if x['id'] == i), None)
            t = t or r
            row.append('—' if r is None else '%s %.0f s, %.1f m, end %.2f m' % (
                'OK' if r['success'] else r['status'], r['time'], r['path'], r['final_dist']))
        print('| %d | %.2f | %s | %s |' % (i, t['straight'], 'yes' if t['line_clear'] else 'no', ' | '.join(row)))


if __name__ == '__main__':
    main()
