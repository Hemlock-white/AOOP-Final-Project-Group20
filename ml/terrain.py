"""Maps: regions of the six terrain classes plus obstacles, with a guaranteed path.

make_map(rng, params) -> grid (H, W) int8, start (x, y), goal (x, y), meta dict
    1. Voronoi regions (n_regions seeds); each region gets a terrain class drawn with
       params["weights"] (smooth, bumpy, rough, slippery, soft, slope)
    2. straight walls (horizontal / vertical, 1 cell thick) and scattered obstacle cells
    3. start / goal on free cells at least min_dist apart (geometric), reachable
meta keeps every random choice so coverage.py can explain which maps produced which data.

DEFAULT_PARAMS = training distribution; OOD_PARAMS = deliberately different test set
(bigger map, smaller regions -> more style switches, more walls, more rough/slippery).
"""

import numpy as np

from .env import OBSTACLE, Terrain
from .graph import grid_distance

DEFAULT_PARAMS = dict(size=24, n_regions=(6, 14), weights=(0.30, 0.14, 0.14, 0.14, 0.14, 0.14),
                      n_walls=(2, 5), wall_len=(4, 10), obstacles=0.04, min_dist=12)
OOD_PARAMS = dict(size=32, n_regions=(18, 30), weights=(0.15, 0.15, 0.22, 0.22, 0.13, 0.13),
                  n_walls=(5, 9), wall_len=(5, 14), obstacles=0.07, min_dist=18)


def reachable(grid, start, goal):
    """Every terrain is crossable by some style (careful has speed > 0 everywhere), so a
    path exists iff the goal is geometrically connected to the start."""
    return np.isfinite(grid_distance(grid != OBSTACLE, goal)[start[1], start[0]])


def make_map(rng, params=DEFAULT_PARAMS, max_tries=100):
    n = params["size"]
    for _ in range(max_tries):
        k = int(rng.integers(params["n_regions"][0], params["n_regions"][1] + 1))
        seeds = rng.uniform(0, n, size=(k, 2))
        terr = rng.choice(6, size=k, p=np.asarray(params["weights"]) / np.sum(params["weights"]))
        yy, xx = np.mgrid[0:n, 0:n]
        d = (xx[..., None] + 0.5 - seeds[:, 0]) ** 2 + (yy[..., None] + 0.5 - seeds[:, 1]) ** 2
        grid = terr[np.argmin(d, axis=-1)].astype(np.int8)
        n_walls = int(rng.integers(params["n_walls"][0], params["n_walls"][1] + 1))
        for _ in range(n_walls):
            L = int(rng.integers(params["wall_len"][0], params["wall_len"][1] + 1))
            x0, y0 = int(rng.integers(0, n)), int(rng.integers(0, n))
            if rng.random() < 0.5:
                grid[y0, x0:x0 + L] = OBSTACLE
            else:
                grid[y0:y0 + L, x0] = OBSTACLE
        grid[rng.random((n, n)) < params["obstacles"]] = OBSTACLE
        free = np.argwhere(grid != OBSTACLE)
        for _ in range(50):
            sy, sx = free[rng.integers(len(free))]
            gy, gx = free[rng.integers(len(free))]
            if np.hypot(sx - gx, sy - gy) >= params["min_dist"] and reachable(grid, (sx, sy), (gx, gy)):
                meta = dict(n_regions=k, region_terrain=terr.tolist(), n_walls=n_walls,
                            params={kk: (list(v) if isinstance(v, tuple) else v)
                                    for kk, v in params.items()})
                return grid, (int(sx), int(sy)), (int(gx), int(gy)), meta
    raise RuntimeError("could not make a connected map")


def random_start(rng, grid, goal, min_dist=6):
    """Another free start cell connected to the goal (extra demonstrations per map)."""
    d = grid_distance(grid != OBSTACLE, goal)
    ok = np.argwhere(np.isfinite(d) & (d >= min_dist))
    y, x = ok[rng.integers(len(ok))]
    return int(x), int(y)


def hand_made_cases():
    """Three fixed maps that force style changes. Each: dict(name, grid, start, goal, expect)."""
    S, B, R, P, F, L, O = (int(Terrain.SMOOTH), int(Terrain.BUMPY), int(Terrain.ROUGH),
                           int(Terrain.SLIPPERY), int(Terrain.SOFT), int(Terrain.SLOPE), OBSTACLE)
    cases = []

    # 1. corridor with a rough band across it: fast -> careful on the band -> fast
    g = np.full((7, 24), S, np.int8)
    g[0, :] = O
    g[-1, :] = O
    g[1:-1, 10:14] = R
    cases.append(dict(name="rough_band", grid=g, start=(1, 3), goal=(22, 3),
                      expect="fast on smooth, careful on the 4-cell rough band, fast again"))

    # 2. a slippery block in the straight line, smooth way around it: detour
    g = np.full((13, 22), S, np.int8)
    g[2:11, 7:15] = P
    cases.append(dict(name="slippery_detour", grid=g, start=(1, 6), goal=(20, 6),
                      expect="goes round the slippery block on smooth ground in fast style"))

    # 3. bands of different terrain, a wall with two gaps
    g = np.full((12, 26), S, np.int8)
    g[:, 5:9] = B
    g[:, 9:13] = L
    g[:, 13:16] = F
    g[:, 16:20] = R
    g[:, 20:26] = S
    g[:, 11] = O
    g[2, 11] = L
    g[9, 11] = L
    cases.append(dict(name="mixed_bands", grid=g, start=(1, 6), goal=(24, 6),
                      expect="fast on smooth, normal on bumpy/slope/soft, careful on rough, "
                             "through one wall gap"))
    return cases
