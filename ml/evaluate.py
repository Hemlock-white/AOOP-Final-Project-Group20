"""Main script of IL stage 2 (evaluation, proposal 5.3).

    python -m ml.evaluate --split test --ckpt checkpoints/bc_best.pt

For every map of the split, run each method closed-loop:
    obs = env.reset(...); while not done: a = method(obs); obs, dt, done, info = env.step(a)
Methods: all_hexapod, rule_n(N), bc, expert.
Writes results/table_<split>.md (success rate + 95 % Wilson interval,
time / expert time, morph count, failure types) and
results/rollouts_<split>.npz (per-step labels, for coverage.py --failures).
"""

import argparse


def wilson(k, n, z=1.96):
    raise NotImplementedError


def rollout(policy, env, grid, start, goal, max_steps=400):
    raise NotImplementedError


def rollout_success(net, maps):
    """Used by train_bc for checkpoint selection on validation maps."""
    raise NotImplementedError


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", default="test")
    parser.add_argument("--ckpt", default="checkpoints/bc_best.pt")
    args = parser.parse_args()
    raise NotImplementedError


if __name__ == "__main__":
    main()
