# Work package B: IL stage 1 — known map, hexapod gait styles

Branch: `adv/il-stage1` (from `adv/shell-sensors-nav`). Code and data map: `ml/README.md`.
Scope (21 Dec 2026, replaces the walk / roll / morph scope): **hexapod mode only.** The robot must
reach a user-given goal as fast as possible over mixed terrain, avoid obstacles, and pick one of
four gait styles (fast, normal, steady, careful) for each stretch of terrain. In stage 1 the whole
map (terrain classes and obstacles) is known. The policy is learned by behaviour cloning (BC) from
an expert planner.

## Model in one paragraph

Grid of 0.25 m cells; six terrain classes (smooth, bumpy, rough, slippery, soft, slope) plus
obstacle. An action is one move to one of the 8 neighbours in one style (32 actions). The time of
a move is half its length in the current cell plus half in the target cell, each divided by
`speed[style][terrain]`, plus `switch_time` (2 s, one gait cycle) when the style changes. Every
move draws a fall/stuck event from `fail_rate` (per metre, turned into a hazard); a draw ends the
episode as a failure. The expert minimises expected cost `time + K * hazard` (K = fail penalty,
default 600 s: a fall ends the mission, so the planner only accepts 1 % more fall risk
if it saves at least 6 s; K = 120 s was tried first and made the expert fall more often than
the rule-based baseline) by Dijkstra over (cell, style). Speeds come from `ml/speed_table.yaml` (format of
`session_briefs/00_common.md`), assumed until session 乙 measures them in Gazebo.

## Steps

| Step | File | Done when |
|---|---|---|
| 1 | this file, `C_il_stage2.md` | new scope written down and committed |
| 2 | `ml/speed_table.yaml`, `ml/styles.py`, `ml/env.py` | `GaitStyle` strategy, `GridNavEnv` → `KnownMapEnv` / `UnknownMapEnv`; `tests/test_env.py` passes |
| 3 | `ml/terrain.py`, `ml/render.py` | random maps (regions of six terrains + obstacles) and 3 hand-made maps render to `reports/maps/*.png` |
| 4 | `ml/expert.py` | Dijkstra over (cell, style) equals brute force on tiny maps; replay time = planned cost; hand-made maps switch style where expected |
| 5 | `ml/collect.py`, `ml/coverage.py` | `data/demos_{train,val,test,ood}.npz`; coverage report (samples per terrain × style, per switch type) |
| 6 | `ml/policy.py`, `ml/train_bc.py`, `ml/baselines.py` | `Policy.act(obs)` for expert, BC, always-normal, rule-based; `checkpoints/bc_stage1.pt` chosen by validation rollouts |
| 7 | `ml/evaluate.py` | `results/table_stage1_{test,ood}.md`: success rate (Wilson 95 %), time / expert time, falls, switches |
| 8 | `ml/tests/` | `python -m pytest ml/tests` passes |

When session 乙 writes `wt-gait/shellbot_pkg/config/style_speed_table.yaml`, copy it into
`ml/speed_table.yaml` (its `source:` block says which entries are measured) and rerun steps 5–7.

## Object-oriented design (for the report)

* `Policy` (abstract, `reset(env)`, `act(obs) -> action`): `ExpertPolicy`, `BCPolicy`,
  `AlwaysNormalPolicy`, `RuleBasedPolicy`.
* `GaitStyle` (Strategy): one object per style; the environment asks the style for the time
  and hazard of a stretch of terrain and never looks at style names.
* `GridNavEnv` (abstract) → `KnownMapEnv` (belief = true map) and `UnknownMapEnv` (stage 2).
