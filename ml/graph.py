"""Vectorised graphs over the grid, solved with scipy's Dijkstra.

grid_distance(passable, goal)               geometric 8-connected distance to the goal (cells)
style_graph(grid, table, fail_penalty)      sparse graph over states (cell, style)
cost_to_go(grid, goal, table, fail_penalty) V[y, x, style] = min expected cost to the goal

State (cell, s) means "the robot is in `cell` and its last move used style s". An edge
(c, s) -> (c', s') is one move in style s' with weight
    switch_time [s != s'] + (L/2)(1/v[s'][T(c)] + 1/v[s'][T(c')]) + K (L/2)(lam[s'][T(c)] + lam[s'][T(c')])
the same numbers as env.move_cost (+ K * hazard); test_expert.py checks they agree.
"""

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .env import DIRS, N_CODES, OBSTACLE


def _shift_valid(passable, dx, dy):
    """mask[y, x] = a move (dx, dy) from (x, y) stays on passable cells and cuts no corner."""
    h, w = passable.shape
    ok = np.zeros((h, w), bool)
    ys, ye = max(0, -dy), h - max(0, dy)
    xs, xe = max(0, -dx), w - max(0, dx)
    ok[ys:ye, xs:xe] = passable[ys:ye, xs:xe] & passable[ys + dy:ye + dy, xs + dx:xe + dx]
    if dx and dy:
        side_x = np.zeros((h, w), bool)
        side_y = np.zeros((h, w), bool)
        side_x[ys:ye, xs:xe] = passable[ys:ye, xs + dx:xe + dx]
        side_y[ys:ye, xs:xe] = passable[ys + dy:ye + dy, xs:xe]
        ok &= side_x & side_y
    return ok


def grid_distance(passable, goal):
    h, w = passable.shape
    idx = np.arange(h * w).reshape(h, w)
    rows, cols, wts = [], [], []
    for dx, dy in DIRS:
        ok = _shift_valid(passable, dx, dy)
        ys, xs = np.nonzero(ok)
        rows.append(idx[ys, xs])
        cols.append(idx[ys + dy, xs + dx])
        wts.append(np.full(len(ys), np.hypot(dx, dy)))
    g = csr_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                   shape=(h * w, h * w))
    d = dijkstra(g, directed=False, indices=idx[goal[1], goal[0]])
    return d.reshape(h, w)


def style_graph(grid, table, fail_penalty):
    """csr_matrix (N, N), N = H*W*S, node = (y*W + x)*S + s."""
    grid = np.asarray(grid)
    h, w = grid.shape
    S = table.n_styles
    tt, hh = table.half_cell_arrays(N_CODES)           # (S, N_CODES), half straight cell
    fin = np.isfinite(tt)                              # traversable (style, code)
    half_cost = np.where(fin, tt + fail_penalty * np.where(fin, hh, 0.0), np.inf)
    passable = grid != OBSTACLE
    cell = np.arange(h * w).reshape(h, w)
    rows, cols, wts = [], [], []
    for dx, dy in DIRS:
        f = np.hypot(dx, dy)
        ok = _shift_valid(passable, dx, dy)
        ys, xs = np.nonzero(ok)
        a, b = grid[ys, xs], grid[ys + dy, xs + dx]
        for s_new in range(S):
            base = f * (half_cost[s_new, a] + half_cost[s_new, b])
            fin = np.isfinite(base)
            src_c, dst_c, base = cell[ys[fin], xs[fin]], cell[ys[fin] + dy, xs[fin] + dx], base[fin]
            for s_old in range(S):
                rows.append(src_c * S + s_old)
                cols.append(dst_c * S + s_new)
                wts.append(base + (table.switch_time if s_old != s_new else 0.0))
    n = h * w * S
    return csr_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                      shape=(n, n))


def cost_to_go(grid, goal, table, fail_penalty, graph=None):
    """V (H, W, S): least expected cost (time + K * hazard) from (cell, last style) to the goal."""
    h, w = np.asarray(grid).shape
    S = table.n_styles
    g = style_graph(grid, table, fail_penalty) if graph is None else graph
    gc = (goal[1] * w + goal[0]) * S
    d = dijkstra(g.T.tocsr(), directed=True, indices=list(range(gc, gc + S)), min_only=True)
    return d.reshape(h, w, S)
