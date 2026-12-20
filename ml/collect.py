"""Make maps and expert demonstrations.

    python -m ml.collect --stage 1 --split train      (all splits: --split all)

Per map: Expert (cost-to-go on the TRUE map) -> environment rollout from the map's start
(+ extra random starts on train maps) -> at every step store the observation the robot has
(stage 1: true map, stage 2: belief map of UnknownMapEnv) and the expert's action.
In stage 2 the expert is privileged: it sees the whole map, the learner only the belief.
Demonstration rollouts draw no falls (fail_penalty 0 in "penalty" mode), so every demo
reaches the goal; falls are drawn in evaluation.

Writes ml/data/stage<k>/maps_<split>.npz   grids (M,H,W), starts (M,2), goals (M,2)
       ml/data/stage<k>/demos_<split>.npz  patch (N,P,P) int8, dist (N,P,P) f16, style, goal,
                                           action, map_id, + labels for coverage.py:
                                           terrain_here, terrain_next, prev_style, new_style
"""

import argparse
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from .env import KnownMapEnv, UnknownMapEnv, decode, move_target
from .expert import Expert
from .styles import SpeedTable
from .terrain import DEFAULT_PARAMS, OOD_PARAMS, make_map, random_start

DATA = Path(__file__).with_name("data")
SPLITS = {  # name: (n_maps, seed0, params, extra starts per map)
    "train": (1000, 0, DEFAULT_PARAMS, 3),
    "val": (60, 10_000, DEFAULT_PARAMS, 0),
    "test": (100, 20_000, DEFAULT_PARAMS, 0),
    "ood": (60, 30_000, OOD_PARAMS, 0),
}


def make_env(stage, table, **kw):
    return (KnownMapEnv if stage == 1 else UnknownMapEnv)(table, **kw)


def make_maps(split):
    n, seed0, params, _ = SPLITS[split]
    maps = [make_map(np.random.default_rng(seed0 + i), params) for i in range(n)]
    return (np.stack([m[0] for m in maps]), np.array([m[1] for m in maps]),
            np.array([m[2] for m in maps]))


def rollout_expert(env, expert, grid, start, goal, seed, policy=None, max_steps=None):
    """Run `policy` (default: the expert) in env, label every visited state with the
    expert's action. Returns list of (obs, expert_action, labels)."""
    rows = []
    obs = env.reset(grid, start, goal, seed=seed)
    n_s = env.table.n_styles
    steps = 0
    while not env.done:
        a_exp = expert.best_action(env.x, env.y, env.style)
        d, s_new = decode(a_exp, n_s)
        nx, ny = move_target(grid, env.x, env.y, d)
        rows.append((obs, a_exp, (int(grid[env.y, env.x]), int(grid[ny, nx]), env.style, s_new)))
        a = a_exp if policy is None else policy.act(obs)
        obs, _, _, _ = env.step(a)
        steps += 1
        if max_steps and steps >= max_steps:
            break
    return rows


def stack(rows, map_ids):
    obs = [r[0] for r in rows]
    lab = np.array([r[2] for r in rows], np.int8).reshape(-1, 4)
    return dict(patch=np.stack([o["patch"] for o in obs]).astype(np.int8),
                dist=np.stack([o["dist"] for o in obs]).astype(np.float16),
                style=np.array([o["style"] for o in obs], np.int8),
                goal=np.stack([o["goal"] for o in obs]).astype(np.float32),
                action=np.array([r[1] for r in rows], np.int16),
                map_id=np.array(map_ids, np.int32),
                terrain_here=lab[:, 0], terrain_next=lab[:, 1],
                prev_style=lab[:, 2], new_style=lab[:, 3])


def _demos_one_map(args):
    stage, split, i, grid, start, goal = args
    table = SpeedTable.load()
    env = make_env(stage, table, fail_mode="penalty", fail_penalty=0.0)
    ex = Expert(grid, goal, table)
    n_extra = SPLITS[split][3]
    rng = np.random.default_rng(SPLITS[split][1] + i + 777)
    starts = [tuple(start)] + [random_start(rng, grid, goal) for _ in range(n_extra)]
    rows = []
    for k, s in enumerate(starts):
        rows += rollout_expert(env, ex, grid, s, goal, seed=1000 * i + k)
    return rows, [i] * len(rows)


def collect(stage, split, workers=6):
    out = DATA / f"stage{stage}"
    out.mkdir(parents=True, exist_ok=True)
    grids, starts, goals = make_maps(split)
    np.savez_compressed(out / f"maps_{split}.npz", grids=grids, starts=starts, goals=goals)
    jobs = [(stage, split, i, grids[i], starts[i], goals[i]) for i in range(len(grids))]
    with Pool(workers) as pool:
        res = pool.map(_demos_one_map, jobs)
    rows = [r for rr, _ in res for r in rr]
    ids = [m for _, mm in res for m in mm]
    np.savez_compressed(out / f"demos_{split}.npz", **stack(rows, ids))
    print(f"stage {stage} {split}: {len(grids)} maps, {len(rows)} samples -> {out}")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--stage", type=int, default=1, choices=(1, 2))
    p.add_argument("--split", default="all")
    p.add_argument("--workers", type=int, default=6)
    a = p.parse_args()
    for split in (SPLITS if a.split == "all" else [a.split]):
        collect(a.stage, split, a.workers)


if __name__ == "__main__":
    main()
