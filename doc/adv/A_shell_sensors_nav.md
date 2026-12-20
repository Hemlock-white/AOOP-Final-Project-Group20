# Work package A: shell rolling, simulated sensors, autonomous pipeline

Branch: `adv/shell-sensors-nav` (from `main`).
Proposal: `../../../ShellBot_兩天進階提案.md`, sections 2 and 6. Report draft: `../../../ShellBot_Advanced_Report_Draft.md`.
Status (19 Dec 2026): LiDAR, IMU and the mode manager work in Gazebo. The shell-push
gait is re-planned from the literature and the MorpHex video, and implemented (step 5,
open loop). Gazebo tests (19 Dec, below): the gait runs as designed, but **the closed robot
does not tip onto its side**. It is a roly-poly (mass centre 22.9 mm below the sphere centre),
so the rolling of [1] does not apply as is. A decision on the next gait is needed.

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
6. ✅ Gazebo tests of the gait, without and with the IMU (results below). It does not roll.
7. ✅ ALIGNING checked in the autonomous pipeline (works; heading lost while morphing).
8. ⏳ Decide how to move the roly-poly sphere and whether to fix the closing / idle spin; then the IMU contact leg and the full navigation test.

## How to run (current state)

```bash
# inside the container (catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 once)
roslaunch shellbot_pkg autonomous.launch                       # GUI + RViz, then a 2D Nav Goal
roslaunch shellbot_pkg autonomous.launch use_imu:=false        # no imu_monitor, fixed waits
python -m pytest shellbot_pkg/test -q
```

In shell mode, a forward `/cmd_vel` runs tip and the roll steps, and `/mode hexapod` runs the
stand-up first; in Gazebo the robot leans and comes back upright instead of rolling (see tests).
Container note: `roslaunch`/`xacro` need the system `defusedxml`, the nodes need conda's
`scipy`; with conda first in `PATH`, add `/usr/lib/python3/dist-packages` to the end of `PYTHONPATH`.

## Gazebo tests of the gait (19 Dec 2026)

Setup: `roslaunch shellbot_pkg gait_test.launch [use_imu:=true]` (no navigation), world
`worlds/flat.world` (gravity on, step 0.001 s as `new_world.world`, real-time factor 0.98).
Tools in `shellbot_pkg/test/sim/`. Distances from Gazebo ground truth, not odometry.
The first run used `empty.world`, whose gravity is **0**: the robot floated and nothing it did
could move it. Those numbers are discarded.

| Test | Result |
|---|---|
| T0 kinematic check in the container | same numbers as offline; unit tests 2/2 pass (pytest is not installed in the image: run with a small shim) |
| T1 whole gait, no IMU, 20 s forward | phases in order: hold → tip → side → roll ×n → right → `to_hexapod`; opens back to hexapod fine. Net 9.1 cm, of which −4.8 cm along the rolling direction: **no rolling** |
| T3 whole gait, with IMU | same; `/shell_state` publishes (tilt, settled). Net 8.5 cm, −6.6 cm along: **no rolling** |
| kick, shell 6, 0.4 rad + 10 mm | max tilt 21.5°, stays leaning at 20° |
| kick, shells 1, 5, 6, fast (0.3 s) | max 35–37°; while held it leans stably at 24.6°; back upright when the shells close |
| kick + opposite shells pulled in 10 mm | max 36.9°, back upright |
| closed robot placed at 90° (measurement only) | back upright in 2.5 s |
| mass centre (`com.py`) | 3.758 kg; **22.9 mm below** the centre of the sphere fitted to the shells (r = 156.7 mm). Lower shells 0.912 kg at −82 mm, lower-leg links 0.90 kg at −32 mm, upper shells 0.798 kg at +21 mm, body 1.007 kg at −3 mm |
| closed robot under its weight | lower shells pushed ~39 mm out, θ +0.34 rad; q3 / q4 motors at their limits (0.88 / 0.74 N·m) |
| closed robot, nothing commanded (`yaw_idle.py`) | joints chatter (up to 10 rad/s) and the robot spins ~20°/s. **Same on `main`**: a baseline problem, not from this branch |

What it means:
- [1] assumes the mass centre at the sphere centre, so lying on the side is neutral and a small
  push rolls it. ShellBot is bottom-heavy (all lower-leg drives are in the lower half): on its
  side gravity pulls it back upright with ~3.758·9.81·0.0229 ≈ 0.84 N·m. That is also why
  1 N·m did not tip it and 2.5 N·m did (first round).
- The offline check put the mass centre near the sphere centre (−6.1 vs −7.3 mm): its shell
  centroid approximation and the rigid closed shape were wrong. It was necessary, not sufficient.
- The upper-shell inertial origin (+21 mm) looks low for a half shell (≈ +78 mm expected); even
  corrected, the mass centre stays ~11 mm low.
- The idle spin makes the heading chosen by ALIGNING drift while the robot is closed.

ALIGNING (`roslaunch shellbot_pkg autonomous.launch hide_gazebo:=true rviz:=false [use_imu:=…]`,
goal (3.5, 0.3), `test/sim/align_probe.py`; error = path heading − (yaw + 18°), map frame):

| Run | ALIGNING | error when closing starts | error at ROLL start |
|---|---|---|---|
| no IMU, start near the path | passes at once | 1.1° | −105° |
| with IMU, start near the path | passes at once | −2.9° | −75° |
| no IMU, start yaw set to 90° (set-up only) | turns −103° → 1.4° in 6.5 s | 1.4° | −106° |

ALIGNING itself works; the heading it sets is lost during the 20 s of `to_shell` (the same spin
as the idle closed robot). In ROLL the robot moved 5–9 cm in 75 s, so the walk → roll → walk
navigation test cannot pass yet.

Open decisions (not implemented): which shell locomotion suits a roly-poly (e.g. leaning on a
kickstand of shells, rocking), whether to check the URDF inertials, whether to fix the closed-pose
chatter first.

## Yaw fix and re-test (20 Dec 2026)

Three separate yaw sources, all present on `main` (full argument: report §6.6):

| Source | When | Cause | Change |
|---|---|---|---|
| Limp start | first 0.5 s | spawned at z 0.2 with `-unpause`; joints limp until the controllers load, robot collapses, legs 2 and 5 swing on q1 | `init_gazebo.launch`: z 0.166, no `-unpause`; new node `unpause_when_ready.py` unpauses once `shellbot_legs_controller` is loaded |
| Bang-bang chatter | always | PID p = 10000 against 0.74–0.88 N·m limits saturates at ~0.1 mrad; asymmetric q1 vibration yaws the body | `shellbot_control_simulated.yaml`: p = 300, d = 0.1, then p = 100, d = 0.1 (stable with higher effort limits) |
| Closing fan | closing step 1 | all six planted feet moved round the body by ~0.7·q1 | `mode_manager.py`: ALIGNING aims `MORPH_YAW` short of the path (72° with p = 300, 71° with p = 100) |

| Check | Before | After |
|---|---|---|
| start-up yaw | −7.8° | −0.4° |
| hexapod idle | −0.7°/s | 0.0° (3 runs) |
| walk 20 s | 44 mm sideways, −2.1° | 3–7 mm, ±0.6° |
| closed idle 20 s | 68° turn | 0.0° (3 runs) |
| closing yaw (`morph_yaw.py 5`) | | +72.2° ± 1.1° (p = 300); +71.0° ± 0.3° (p = 100); opening about −78° |
| ALIGNING error at ROLL start | −75…−106° | +4.0°, −6.4° |
| gait 20 s rolling | 8–9 cm | 0.3 cm |
| kick 1 / 3 / retract shells | 21.7 / 37.2 / 49.9° | 0.1 / 35.4 / 37.1° (stays 15.1°) |
| released at 90° | upright in 2.5 s | 13° in one run, upright in 3.5 s in another |

The earlier gait displacement and the single-shell tilt came from the chatter. q3 saturates at 0.88 N·m when one shell pushes. An IK that integrates from its previous command (tried on a copy only) did not change this, so the IK was left as is.

## Upper shells and motor torque (21 Dec 2026)

Copies of the files only (`hold_pose.py`, `effort_log.py`, torque-level URDF copies; see `test/sim/README.md`).

- Opening the upper shells lowers the mass centre (0.1442 → 0.1417 m at 30°; 45° reaches the same pose); `up_quote` is already at its maximum when closed. Released at 90°: 10.5° with them open vs 13.7° closed.
- Mass centre vs the lower-shell sphere: 13.6 mm low (22.9 mm was against the all-shell fit).
- p = 300, d = 0.1 oscillates once the effort limits exceed the half-stall values; p = 100, d = 0.1 is stable up to 2.05 N·m and is now the default.

| q3 / q4 limit (p = 100) | kick 1 shell | kick 3 shells | prop out, released at 90° | gait 20 s |
|---|---|---|---|---|
| 50% stall (0.88 / 0.74) | 0.4° | 33.5° | 111.5° | 0.3 cm |
| 70% (1.24 / 1.03) | 1.4° | 38.0° | 76.4° | 0.5 cm |
| 100% (1.77 / 1.47) | 24.1° | 39.2° | 74.7° | 1.2 cm |
| XM430 class (2.05) | 29.6° | 40.5° | 74.1° | 5.0 cm back |

More torque does not tip the robot onto its side (the shells' reach limits the tilt to about 40°), and a prop holds it there at any level. Gazebo has no torque-speed curve, so the higher rows are optimistic. The bottleneck is the transition from upright to the side.

## Flat bottom and ideal-sphere test (21 Dec 2026)

Copies of the files only; scripts in `test/sim/` (`roll_side.py`, `tilt_profile.py`, `round_cap.py`, `lift.py`, `still.py`).

- Placed on its side (tip skipped), the robot rights itself in the first roll step; with a prop it stays down, but no push moved it to the next sector.
- Chassis mass up 25/51/75 mm (COM 9.7/2.9 mm below, 3.6 mm above the lower-shell centre): stays on its side (~65°), but kick 1 shell still 0.4°, gait 0.
- The closed robot stands on a ring of ~51 mm radius (shell tips; the cap within 15° of the pole is ~9 mm recessed). Starting torque to tip ≈ 1.7 N·m, independent of COM height.
- Rounded shell mesh fails in Gazebo: closing ends at the flat-bottom height, and q3 cannot carry the weight near the pole (two q3 saturate even at 2.05 N·m).
- Ideal sphere collision on the chassis (r 0.168 m, load on the body), half-stall torque:

| Test | flat bottom | ideal sphere | ideal sphere, COM centred |
|---|---|---|---|
| kick 1 shell | 0.4° | 18.4° | 28.9° |
| kick 3 shells | 33.5° | 36.0° | 68.2° |
| released at 90° | 13.7° | 15.7° | 4.5° then 62.5° |
| gait 20 s | 0.3 cm | 2.2 cm | 2.73 m, uncontrolled (2.31 m backwards, 1.45 m sideways, ends lying at 128°) |

Next: body-borne round bottom + higher closing end + centred mass, then closed-loop (IMU-chosen) pushes; ODE has no rolling resistance, so the 2.73 m is optimistic.

## Realistic re-run (21 Dec 2026)

Model copies from `test/sim/model_variant.sh`: back-EMF joint damping (AX-12A 0.24, AX-18A 0.18 N·m·s/rad, implicit), effort clip at half or full stall, body angular decay (spin time constant 5–8 s), and a bottom cap (r 0.168 m, 17°, on the body) instead of the ideal sphere. Saturated joints now turn at 2–4 rad/s (half stall), at most 6.6 rad/s (full).

| Test | flat ½ | flat full | cap ½ | cap full | cap + COM ½ | cap + COM full |
|---|---|---|---|---|---|---|
| kick 1 shell | 4.6° | 15.1° | 17.0° | 17.2° | 29.7° | 41.4° |
| kick 3 shells, max (final) | 25.7° (0) | 25.3° (0) | 42.4° (29.6) | 39.2° (31.9) | 41.5° (29.4) | 70.5° (66.1) |
| released at 90° | | | 29.6° | 31.8° | 65.4° | 66.1° |
| gait 20 s | 0.2 cm | 0.3 cm | 0.3 cm | 14 cm random | 24 cm random | 21 cm random |

Cap + centred mass + full torque tips the robot to ~66° and it stays there. Without the centred mass the cap leaves a resting tilt at ~30° (cause not found). The roll stays uncontrolled; closed-loop pushes are the next step.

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
