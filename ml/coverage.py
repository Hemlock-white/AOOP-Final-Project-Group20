"""Data-coverage report (proposal 5.2).

    python -m ml.coverage --split train

Cells = mode (2) x smooth-run bin (4) x next terrain (5) = 40.
Checks
    * each decision type (keep hex, hex->shell, keep shell, shell->hex) >= 200
    * each reachable cell >= 20 samples (IMPOSSIBLE_CELLS are excluded)
Outputs
    reports/coverage_<split>.png   heat map of samples per cell
    printed list of cells below spec
After evaluation (stage 2), --failures results/rollouts_test.npz overlays
success rate per cell, to see whether failures sit where data is thin.
"""

import argparse

import numpy as np

MIN_PER_DECISION = 200
MIN_PER_CELL = 20
IMPOSSIBLE_CELLS = set()   # TODO: e.g. (SHELL, any run, BUMPY directly ahead and not morphing)


def count_cells(demos):
    raise NotImplementedError


def decision_types(demos):
    raise NotImplementedError


def plot(counts, path):
    raise NotImplementedError


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", default="train")
    parser.add_argument("--failures", default=None)
    args = parser.parse_args()
    raise NotImplementedError


if __name__ == "__main__":
    main()
