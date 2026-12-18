"""Random maps with a guaranteed path.

make_map(rng, params) -> grid (H, W) int8, start (x, y), goal (x, y), meta dict
    1. fill SMOOTH
    2. drop rectangular blocks of SLIPPERY / DRAGGY / BUMPY
       (block size range controls how long smooth runs are -> key variable)
    3. drop OBSTACLE cells with density params["obstacles"]
    4. pick start / goal on non-obstacle cells, BFS check reachable for
       HEXAPOD; otherwise resample
meta keeps every random choice (seed, params) so coverage.py can explain
which kinds of maps produced which demonstrations.

DEFAULT_PARAMS is the training distribution; OOD_PARAMS is the deliberately
out-of-range test set (longer smooth runs, denser obstacles).
"""

import numpy as np

from .env import Terrain

DEFAULT_PARAMS = dict(size=20, n_blocks=(3, 7), block_side=(2, 8), obstacles=0.08)
OOD_PARAMS = dict(size=20, n_blocks=(1, 3), block_side=(2, 4), obstacles=0.15)


def reachable(grid, start, goal):
    """BFS over cells that a hexapod can enter."""
    raise NotImplementedError


def make_map(rng, params=DEFAULT_PARAMS):
    raise NotImplementedError


def hand_made_cases():
    """Three fixed maps for sanity checks (proposal 5.1):
    short smooth run (stay hexapod), long smooth run (roll),
    smooth then bumpy (open before the bumps)."""
    raise NotImplementedError
