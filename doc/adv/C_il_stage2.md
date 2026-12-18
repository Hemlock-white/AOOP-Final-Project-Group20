# Work package C: IL stage 2 — train BC, closed-loop rollout, Gazebo check

Branch: `adv/il-stage2` (from `adv/il-stage1`).
Proposal sections 4.2, 5.3, 5.4.

| Step | File | Done when |
|---|---|---|
| 1 | `ml/policy.py` | `tests/test_policy.py` passes |
| 2 | `ml/baselines.py` | all-hexapod and rule-N run on the val maps |
| 3 | `ml/train_bc.py` | `checkpoints/bc_best.pt`, chosen by val rollout success |
| 4 | `ml/evaluate.py` | `results/table_test.md` with all four methods |
| 5 | `ml/coverage.py --failures` | success-per-cell overlay |
| 6 | `ml/gazebo_replay.py` | 2 routes run in Gazebo, times compared with 2D |
