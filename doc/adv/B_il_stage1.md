# Work package B: IL stage 1 — simulator, expert, demonstrations, coverage

Branch: `adv/il-stage1` (from `adv/shell-sensors-nav`).
Proposal sections 3, 4.1, 5.1, 5.2. Code and data map: `ml/README.md`.

| Step | File | Done when |
|---|---|---|
| 1 | `ml/env.py` + `ml/speed_table.yaml` | `tests/test_env.py` passes |
| 2 | `ml/terrain.py`, `ml/render.py` | a random map and the 3 hand-made maps render |
| 3 | `ml/expert.py` | `tests/test_expert.py` passes; hand-made cases morph where expected |
| 4 | `ml/collect.py` | `data/demos_{train,val,test,ood}.npz` exist |
| 5 | `ml/coverage.py` | report meets spec (>=200 per decision type, >=20 per reachable cell) |

When Gazebo numbers arrive (work package A, step 5), replace the "assumed"
lines of `speed_table.yaml` and rerun steps 4-5.
