"""Expert: least expected cost over (cell, style).

Why style is part of the search state: the same cell costs different time and risk in each
style, and changing style costs switch_time (one gait cycle). Without the style in the state
the search cannot weigh "switch now" against "keep the current style for two more cells".

cost_to_go (graph.py) gives V[y, x, s] for every state at once (reverse Dijkstra from the goal);
the expert's action anywhere is argmin_a [ cost(a) + V(next state) ]. This gives labels for any
state the learner visits (used for DAgger), not only along the expert's own path.

solve(grid, start, goal, table, K)     -> actions, cells, styles, cost  (deterministic plan)
dijkstra_forward(...)                  -> plain heapq version, only used by tests
brute_force(...)                       -> exhaustive search on tiny maps, only used by tests
"""

import heapq

import numpy as np

from .env import DEFAULT_FAIL_PENALTY, move_cost
from .graph import cost_to_go


class Expert:
    """Holds V for one (map, goal); best_action(x, y, style) at any state."""

    def __init__(self, grid, goal, table, fail_penalty=DEFAULT_FAIL_PENALTY):
        self.grid = np.asarray(grid, np.int8)
        self.goal = tuple(goal)
        self.table = table
        self.K = fail_penalty
        self.V = cost_to_go(self.grid, self.goal, table, fail_penalty)

    def q_values(self, x, y, style):
        n_act = 8 * self.table.n_styles
        q = np.full(n_act, np.inf)
        for a in range(n_act):
            mc = move_cost(self.grid, x, y, style, a, self.table)
            if mc is None:
                continue
            dt, hz, (nx, ny) = mc
            s_new = a % self.table.n_styles
            q[a] = dt + self.K * hz + self.V[ny, nx, s_new]
        return q

    def best_action(self, x, y, style):
        q = self.q_values(x, y, style)
        return int(np.argmin(q)) if np.isfinite(q).any() else None

    def value(self, x, y, style):
        return float(self.V[y, x, style])


def solve(grid, start, goal, table, fail_penalty=DEFAULT_FAIL_PENALTY, start_style=1, expert=None):
    """Plan from start: (actions, cells, styles, expected cost). Raises if unreachable."""
    ex = expert or Expert(grid, goal, table, fail_penalty)
    x, y = start
    s = start_style
    if not np.isfinite(ex.V[y, x, s]):
        raise ValueError("goal unreachable")
    actions, cells, styles, cost = [], [(x, y)], [s], 0.0
    while (x, y) != tuple(goal):
        a = ex.best_action(x, y, s)
        dt, hz, (x, y) = move_cost(ex.grid, x, y, s, a, table)
        cost += dt + fail_penalty * hz
        s = a % table.n_styles
        actions.append(a)
        cells.append((x, y))
        styles.append(s)
        if len(actions) > 10 * ex.grid.size:
            raise RuntimeError("expert loop")
    return actions, cells, styles, cost


def dijkstra_forward(grid, start, goal, table, fail_penalty=DEFAULT_FAIL_PENALTY, start_style=1):
    """Textbook heapq Dijkstra over (x, y, style) using env.move_cost. Returns the cost."""
    n_act = 8 * table.n_styles
    start_state = (start[0], start[1], start_style)
    best = {start_state: 0.0}
    pq = [(0.0, start_state)]
    while pq:
        c, (x, y, s) = heapq.heappop(pq)
        if (x, y) == tuple(goal):
            return c
        if c > best.get((x, y, s), np.inf):
            continue
        for a in range(n_act):
            mc = move_cost(grid, x, y, s, a, table)
            if mc is None:
                continue
            dt, hz, (nx, ny) = mc
            st = (nx, ny, a % table.n_styles)
            nc = c + dt + fail_penalty * hz
            if nc < best.get(st, np.inf) - 1e-12:
                best[st] = nc
                heapq.heappush(pq, (nc, st))
    return np.inf


def brute_force(grid, start, goal, table, fail_penalty=DEFAULT_FAIL_PENALTY, start_style=1,
                max_len=5):
    """Cheapest cost over all action sequences of length <= max_len (tiny maps only).

    Breadth-first over sequence length, keeping the cheapest cost per state per length
    (Bellman recursion over lengths, no priority queue, no cost-to-go): an independent
    check of the Dijkstra code paths."""
    n_act = 8 * table.n_styles
    best = np.inf
    frontier = [((start[0], start[1], start_style), 0.0)]
    for _ in range(max_len):
        nxt = {}
        for (x, y, s), c in frontier:
            for a in range(n_act):
                mc = move_cost(grid, x, y, s, a, table)
                if mc is None:
                    continue
                dt, hz, (nx, ny) = mc
                nc = c + dt + fail_penalty * hz
                if (nx, ny) == tuple(goal):
                    best = min(best, nc)
                else:
                    st = (nx, ny, a % table.n_styles)
                    nxt[st] = min(nxt.get(st, np.inf), nc)
        frontier = list(nxt.items())
    return best

