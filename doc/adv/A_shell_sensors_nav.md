# Work package A: shell rolling, simulated sensors, autonomous pipeline

Branch: `adv/shell-sensors-nav` (from `main`).
Proposal: `../../../ShellBot_兩天進階提案.md`, sections 2 and 6. Report draft: `../../../ShellBot_Advanced_Report_Draft.md`.
Status (19 Dec 2026): LiDAR, IMU and the mode manager work in Gazebo. The shell-push
gait is re-planned from the literature and the MorpHex video, and implemented (step 5,
open loop). **Not tested in Gazebo yet**; tests with / without the IMU come next.

## Files

| File | New / changed | Role | Talks to |
|---|---|---|---|
| `shellbot_pkg/models/sensors.urdf.xacro` | new | LiDAR (0.30 m above base_link) + IMU links and Gazebo plugins | publishes `/scan`, `/imu` |
| `shellbot_pkg/models/shell_robot.urdf.xacro` | change (1 include) | includes `sensors.urdf.xacro` | |
| `nav_pkg/config/costmap_scan_params.yaml` | new | costmap obstacle source = `/scan` (both costmaps) | move_base |
| `shellbot_pkg/src/shellbot_pkg/imu_monitor.py` | new node | `/imu` -> `/shell_state` (roll angle, rate, tilt, shake, settled); stub `contact_leg_from_gravity()` for the IMU version of the gait | mode_manager |
| `shellbot_pkg/src/shellbot_pkg/trajectory_handler.py` | change | publishes `/mode_state`; **rolling gait** (phases hold / tip / side / roll / right) next to the closing tools it reuses | |
| `shellbot_pkg/src/shellbot_pkg/shellbot_kinematic_laws.py` | change | closed sphere and rolling model: masses, `CLOSED_Q`, `shell_heading`, `roll_heading`, `solve_center` (exact centre IK), `joint_limits_ok`, `mass_center`, `side_support`, `gravity_torque` (eq. 13–22 of [1]); gait sizes | trajectory_handler, mode_manager |
| `shellbot_pkg/src/shellbot_pkg/mode_manager.py` | new node | WALK → ALIGNING → STOPPING → MORPHING → ROLL; distance and heading rule; `~use_imu` | `/cmd_vel_nav`, plan, `/desired_mode`, `/shell_state`, `/mode_state` -> `/cmd_vel`, `/mode` |
| `shellbot_pkg/launch/autonomous.launch` | new | whole pipeline in one command; args `use_imu`, `auto_switch` | |
| `shellbot_pkg/test/test_shell_gait.py` | new | ROS-free tests: imu maths, path helpers; gait tests come with the testing stage | |
| `shellbot_pkg/test/check_shell_reach.py` | new | offline kinematic check (reach, effect on the support, CLIK tracking) that sized the gait | |

Removed in the clean-up: `roll_drive.py` and `roll_drive.urdf.xacro` (external torque on the
body, no counterpart on the robot), `shell_roll.py` (its push-gait helpers repeated
`closed_center`, `smooth`, `shell_center_pose` of trajectory_handler; its drive law served
roll_drive only), `measure_speed.py` and `terrain_test.world` (they measured the torque
drive; rewritten when testing starts), the path follower and `/cmd_vel_world` in mode_manager.

## The rolling gait (re-planned)

Sources: [1] W. Xu, S. Wang, J. Fu, P. Kang, *A Morphing Mobile Robot with Six-legged and
Spherical Movement Modes*, ICIA 2018 (§IV.A.3, Fig. 10–12, eq. 13–22); [2] Zuccaro,
Mazzolini, Martelli, *Progetto esapode sferico* (kinematics, closure conditions, shell-centre
CLIK; no rolling). PDFs: `Topic-study/專題/mathematical model thesis/`.

* **From [1].** The sphere rolls like a wheel in its equatorial plane (polar axis horizontal).
  Rolling is driven by gravity: the leg sector in contact swings out, the mass centre passes
  the contact point, and τ_G = m g CC' + Σ m_i g r_x (eq. 22) tips the sphere onto the next
  sector. Leg 1 on ground → leg 1 swing → leg 6 on ground → … (Fig. 12). Straight rolling only.
* **Mapped onto this robot.** On the side, the lower shell *behind* the contact (contact + 1
  for forward) pushes 60 mm out along its heading in centre mode (`clik_index = 1`), holds
  1 s while gravity tips the sphere, and comes back (`smooth()` time law, 1.5 s each way).
  Upper shells stay closed. The mass centre comes from `f_center()` and the URDF masses.
* **Not in [1], added from the MorpHex video [V]** (https://youtu.be/HuC6q9kbryw).
  *tip* (01:51–01:56): lower shell 6 (index 5) opens 0.4 rad + 10 mm, its tip goes 39 mm below
  the flat face and the robot falls onto its opposite side (contact leg 2, index 2).
  *right* (~02:12–02:16): the upper shells open together (`up_angle` 0 → 1 → 0), the sphere
  rolls back upright, then `to_hexapod`. Rolling runs along base_link yaw +18°
  (`roll_heading()`); `mode_manager` turns the hexapod to put it on the path (ALIGNING).
* **Open loop vs IMU.** Without the IMU the contact leg is counted (±1 per step); with the IMU
  it is read from gravity in the body frame. Same gait functions, two sources of `contact_leg`.

Kinematic check (`python3 shellbot_pkg/test/check_shell_reach.py`, no ROS): the flat face is
25.7 mm in half-width, the mass centre 151 mm above it (9.6° to tip over). The first attempt's
target (60 mm out with θ + 0.8 rad) has no IK solution; 60 mm alone is reachable. On the side a
push shell touches the ground only beyond ~45 mm; at 60 mm it lifts the sphere ~8 mm behind the
mass centre (+4.8 N·m). CLIK lag at 1.5 s per push: 6.6 mm. No dynamics or contacts: Gazebo decides.

## Plan

1. ✅ Read [1] and [2]; re-plan the gait.
2. ✅ Clean up the branch against `main`.
3. ✅ Structure and docstrings.
4. ✅ Report back.
5. ✅ Implement the gait (open loop) and the kinematic check.
6. ⏳ Tests in Gazebo with and without the IMU; IMU version of the contact leg; navigation tests.

## How to run (current state)

```bash
# inside the container (catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 once)
roslaunch shellbot_pkg autonomous.launch                       # GUI + RViz, then a 2D Nav Goal
roslaunch shellbot_pkg autonomous.launch use_imu:=false        # no imu_monitor, fixed waits
python -m pytest shellbot_pkg/test -q
```

In shell mode, a forward `/cmd_vel` makes the robot tip onto its side and roll one sector per
4 s step; `/mode hexapod` on the side stands it up first. Untested in Gazebo.
Container note: `roslaunch`/`xacro` need the system `defusedxml`, the nodes need conda's
`scipy`; with conda first in `PATH`, add `/usr/lib/python3/dist-packages` to the end of `PYTHONPATH`.

## Results kept from the first round

* **IMU** ✅ `/imu` 100 Hz, `/shell_state` 50 Hz; `settled` = 1 standing, 0 rolling or morphing
  (horizontal angular velocity averaged over 1 s because of ±0.4 rad/s joint jitter).
* **LiDAR** ✅ `/scan` 10 Hz. At 0.20 m the beams hit the robot's own shells, so 0.30 m. An
  unmapped 0.4 × 0.4 × 0.6 m box gives 81 lethal cells; the path keeps 0.64 m from its centre.
* **Mode manager** ✅ (with the removed torque drive): goal (3.5, 0.3) reached in 168 s,
  walk → roll 2.9 m → walk, no manual input. On low friction the opened hexapod never counts as
  settled, hence `MORPH_GRACE`. ALIGNING and `use_imu` are new and not yet run.
* Hexapod speed (cmd 0.05 m/s, 12 s): 0.040–0.050 m/s on four floor patches; the patches were
  too mild to separate terrains.

## Notes for committing

`imu_monitor.py` and `mode_manager.py` need the executable bit (`git add --chmod=+x`) so
`rosrun` works on a fresh clone.
