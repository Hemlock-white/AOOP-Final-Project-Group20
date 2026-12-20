# ml/ — imitation learning of route + gait style for the hexapod (2D grid, no ROS)

Task: reach a goal cell fast over mixed terrain, avoid obstacles, pick a gait style (fast, normal,
steady, careful) per move. Stage 1: known map. Stage 2: unknown map discovered while moving.
Plans: `doc/adv/B_il_stage1.md`, `doc/adv/C_il_stage2.md`.

Install (venv, CPU torch): `python3 -m venv ml/.venv && ml/.venv/bin/pip install numpy scipy matplotlib pyyaml pytest
&& ml/.venv/bin/pip install torch --index-url https://download.pytorch.org/whl/cpu`. Run from the repo root
(`PYTHONPATH=` if a ROS PYTHONPATH is set):

```
python -m pytest ml/tests                    # 30 unit tests
python -m ml.render                          # hand-made and sample maps -> ml/reports/maps/
python -m ml.collect --stage 1 --split all   # maps + expert demos -> ml/data/stage1/
python -m ml.coverage --stage 1              # -> ml/reports/coverage_stage1_train.{md,png}
python -m ml.train_bc --stage 1 --dagger 3   # -> ml/checkpoints/bc_stage1.pt, bc_stage1_dagger.pt
python -m ml.evaluate --stage 1 --split test --ckpt BC=ml/checkpoints/bc_stage1.pt \
       --ckpt "BC+DAgger=ml/checkpoints/bc_stage1_dagger.pt"   # -> ml/results/table_stage1_test.md
```
Stage 2: the same with `--stage 2`.

## Files and classes

| File | Contents |
|---|---|
| `speed_table.yaml` | style speed table, shared format of `session_briefs/00_common.md` (`source:` says measured / assumed) |
| `styles.py` | `GaitStyle` (Strategy: time and hazard of a stretch of terrain), `SpeedTable` |
| `env.py` | `Terrain`, belief codes, `move_cost`; `GridNavEnv` (abstract) → `KnownMapEnv`, `UnknownMapEnv` |
| `graph.py` | vectorised graphs + scipy Dijkstra: distance field, cost-to-go over (cell, style) |
| `expert.py` | `Expert` (cost-to-go, best action anywhere), `solve`, test references |
| `terrain.py` | random maps (Voronoi terrain regions, walls, obstacles), OOD params, 3 hand-made maps |
| `render.py` | map / belief + trajectory coloured by style |
| `policy.py` | `Policy` interface, `PolicyNet`, `BCPolicy` |
| `baselines.py` | `ExpertPolicy` (oracle), `BeliefReplanner`, `AlwaysNormalPolicy`, `RuleBasedPolicy` |
| `collect.py`, `coverage.py` | demonstrations and their coverage report |
| `train_bc.py` | BC with symmetry augmentation, closed-loop checkpoint choice, DAgger |
| `evaluate.py` | closed-loop tables (success + Wilson CI, falls, time ratio, STE, switches) |

## Data passed between files

| Object | Type | Made by | Used by |
|---|---|---|---|
| grid / belief | `np.ndarray[int8] (H, W)`: 0–5 terrain, 6 obstacle, 7 unknown, 8 free-unknown | terrain / env | all |
| obs | `dict(patch (11,11) int8, dist (11,11) f32, style int, goal (2,) f32, pos)` | `env.observe` | policies, collect |
| action | `int` = direction × 4 + style; directions `env.DIRS` | policies | `env.step` |
| demos | `.npz`: patch, dist, style, goal, action, map_id, terrain_here/next, prev/new_style | collect | train_bc, coverage |
