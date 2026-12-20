# Work package C: IL stage 2 — unknown map, discovered while moving

Branch: `adv/il-stage2` (= `adv/il-stage1` merged in; the old morph scaffold is replaced).
Same task as stage 1 (`B_il_stage1.md`): hexapod only, reach the goal fast, avoid obstacles, pick a
gait style per terrain. Difference: the map is **unknown** at the start and discovered while moving.

## Sensor model (`UnknownMapEnv`)

* Obstacles: seen within the LiDAR radius (2 m = 8 cells), with line of sight (an obstacle hides
  the cells behind it). Cells seen by the LiDAR but not under the robot are *free, terrain unknown*.
* Terrain class: known only within 1 cell (the 3×3 block around the robot, i.e. what the legs and a
  downward camera would feel), with a misclassification rate (default 10 %: the class is replaced by
  a random other class). The last reading of a cell is kept.
* Never seen cells are *unknown*. The robot knows the map size, its own cell and the goal cell.
* Idealisations: perfect localisation, LiDAR without noise, 2D occlusion only.

## Steps

| Step | File | Done when |
|---|---|---|
| 1 | `ml/env.py` (`UnknownMapEnv`) | `tests/test_env.py` sensor tests pass (radius, occlusion, terrain radius, misclassification rate) |
| 2 | `ml/collect.py --stage 2` | demonstrations from the **privileged** expert (plans on the true map), observations from the belief map |
| 3 | `ml/baselines.py` | belief replanner (Dijkstra on the belief, unknown terrain assumed smooth), always-normal and rule-based on the belief |
| 4 | `ml/train_bc.py --stage 2` | `checkpoints/bc_stage2.pt`; then DAgger rounds (BC rollouts relabelled by the privileged expert) → `bc_stage2_dagger.pt` |
| 5 | `ml/evaluate.py --stage 2` | `results/table_stage2_{test,ood}.md` with oracle, belief replanner, baselines, BC, BC + DAgger |
| 6 | notes | plan for the Gazebo replay with session 乙's gait styles (route + style sequence → `/gait_style` + `cmd_vel`) |

Numbers are reported with the status (assumed / measured) of each speed-table entry.
