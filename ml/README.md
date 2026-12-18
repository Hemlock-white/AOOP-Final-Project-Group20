# ml/ — learning when to morph (2D grid, no ROS)

Runs with plain Python 3 (numpy, matplotlib, pyyaml; torch for stage 2).
Install: `pip install -r ml/requirements-ml.txt`. Run from the repo root:
`python -m ml.collect`, `python -m ml.coverage`, `python -m pytest ml/tests`.

## Who imports whom

```
speed_table.yaml ──read by──> env.py <──imports── terrain.py (Terrain enum lives in env.py)
                                 ▲  ▲
                expert.py ───────┘  └────── render.py
                    ▲
collect.py (main) ──┴── uses terrain.make_map, env.GridEnv, expert.solve
coverage.py (main) ──── reads data/demos_*.npz, writes reports/coverage_*.png
```

Stage 2 (branch adv/il-stage2) adds policy.py, train_bc.py, baselines.py, evaluate.py.

## Data passed between files

| Object | Type | Made by | Used by |
|---|---|---|---|
| grid | `np.ndarray[int8] (H, W)` of `Terrain` values | terrain.make_map | env, expert, render |
| map meta | `dict` (seed, block sizes, obstacle density) | terrain.make_map | collect -> coverage |
| state | `State(x, y, mode, t)` dataclass | env | expert, collect |
| obs | `dict(patch (9,9) int8, mode int, goal (2,) float)` | env.observe | collect, policy |
| action | `int` 0..4 = up, down, left, right, morph | expert / policy | env.step |
| demos | `.npz`: patch, mode, goal, action, labels, map_id | collect | coverage, train_bc |
