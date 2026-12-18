"""Main script of IL stage 1: run the expert on many maps, save demonstrations.

    python -m ml.collect --split train --n-maps 500 --seed0 0
    python -m ml.collect --split val   --n-maps 100 --seed0 1000
    python -m ml.collect --split test  --n-maps 50  --seed0 2000
    python -m ml.collect --split ood   --n-maps 50  --seed0 3000 --ood

Order of calls per map
    terrain.make_map -> expert.solve -> GridEnv.reset -> for each expert action:
        obs = env.observe(); labels = situation_labels(...); env.step(action)
Saves data/demos_<split>.npz with arrays
    patch (N,9,9) int8, mode (N,), goal (N,2), action (N,), map_id (N,),
    label_mode, label_run_bin, label_next_terrain (N,)  <- for coverage.py
and data/maps_<split>.json with every map's meta.
"""

import argparse

import numpy as np

from . import expert, terrain
from .env import GridEnv

RUN_BINS = (0, 1, 4, 8)   # smooth-run length bins: 0 | 1-3 | 4-7 | 8+


def situation_labels(grid, state, heading):
    """(mode, smooth-run bin ahead, next non-smooth terrain ahead)."""
    raise NotImplementedError


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", required=True)
    parser.add_argument("--n-maps", type=int, default=500)
    parser.add_argument("--seed0", type=int, default=0)
    parser.add_argument("--ood", action="store_true")
    args = parser.parse_args()
    raise NotImplementedError


if __name__ == "__main__":
    main()
