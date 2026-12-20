#!/usr/bin/env python3
"""Fixed start/goal pairs on the packaged map for the Gazebo comparison (and the same tasks on the surrogate).

Start and goal keep >= 0.6 m clearance (move_base's footprint is a 0.9 m square with 0.5 m inflation, so goals
closer to walls would be refused by move_base only). Half the tasks have the straight line blocked.
usage: make_tasks.py out.json [n] [seed]
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from shellbot_rl.maps import OccupancyMap


def line_clear(m, a, b, r):
    n = int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05) + 1
    xs, ys = np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n)
    return bool(np.all(m.clearance(xs, ys) >= r))


def main():
    out = sys.argv[1]
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 12
    rng = np.random.default_rng(int(sys.argv[3]) if len(sys.argv) > 3 else 7)
    m = OccupancyMap.packaged()
    free = m.free_cells(0.6)
    tasks, blocked, open_ = [], 0, 0
    while len(tasks) < n:
        s, g = free[rng.integers(len(free))], free[rng.integers(len(free))]
        d = math.hypot(*(g - s))
        if not (2.0 <= d <= 4.0) or not m.reachable(s, g, 0.45):
            continue
        clear = line_clear(m, s, g, 0.35)
        if clear and open_ >= n // 2 or (not clear) and blocked >= n - n // 2:
            continue
        open_ += clear
        blocked += not clear
        yaw = float(rng.uniform(-math.pi, math.pi))
        tasks.append({'id': len(tasks), 'start': [round(float(s[0]), 2), round(float(s[1]), 2), round(yaw, 3)],
                      'goal': [round(float(g[0]), 2), round(float(g[1]), 2)], 'straight': round(d, 2),
                      'line_clear': clear})
    with open(out, 'w') as f:
        json.dump(tasks, f, indent=1)
    for t in tasks:
        print(t)


if __name__ == '__main__':
    main()
