# Gazebo gait tests (work package A)

Run inside the container, after `roslaunch shellbot_pkg gait_test.launch [use_imu:=true]`
(robot, controllers, IK, trajectory_handler, optional imu_monitor; flat world with gravity, no navigation).

| Script | What it measures |
|---|---|
| `gait_probe.py <roll_s>` | whole gait through the real nodes: close, `/cmd_vel` forward for roll_s, stop, `/mode hexapod`; ground-truth distance along the rolling direction |
| `kick.py <legs> <radial_mm> <opening_rad> <ramp_s> <hold_s> [reset]` | stops trajectory_handler and kicks chosen shells (`leg[:radial[:opening]]`); max / final tilt. `reset` puts the robot upright between experiments (set_model_state, before the kick only) |
| `side.py <tilt_deg> <secs>` | measurement only: places the closed robot at a tilt and releases it |
| `com.py` | mass centre (URDF inertials, Gazebo link poses) vs the sphere fitted to the shell meshes |
| `yaw_idle.py <secs>` | yaw, joint velocity and effort of the robot while nothing is commanded |
| `align_probe.py <x> <y> <timeout_s> [start_yaw_deg]` | with `autonomous.launch`: sends a goal and logs, per mode_manager state, `err` = path heading − rolling direction (yaw + 18°) and `aim` = the error ALIGNING steers to zero (`err` − MORPH_YAW) |
| `morph_yaw.py <cycles>` | closes and opens the robot `cycles` times; yaw change of each closing and opening (ground truth), for `mode_manager.MORPH_YAW` |
| `com.py` (lower-shell line) | last line: COM world height and COM below the lower-shell sphere, which is unaffected by opening the upper shells |
| `hold_pose.py <phi_deg> <prop or -> <ramp_s> <secs> [tilt_deg toward_leg]` | stops trajectory_handler; holds the closed sphere with the upper shells opened by phi and optionally one lower shell as a prop (`leg:radial_mm:opening_rad`); optionally places the robot at a tilt towards a leg and logs it |
| `effort_log.py <L3> <L4>` | run in the background around a test, stop with SIGINT/SIGTERM: share of time the lower q3/q4 are at their effort limits and the joint speed while saturated |
| `tilt_profile.py [out.npz]` | static: mass-centre height vs tilt of the rigid closed robot (shell meshes in their Gazebo poses), for the present mass centre and raised ones; ground footprint; optionally saves the points |
| `round_cap.py <pts.npz> <bottom_shell.stl> <out.stl>` | offline: rounded-bottom shell mesh (recess filled, pole patch) and its tilt profile |
| `roll_side.py <contact> <dir> <steps> [radial opening push settle prop prop_opening]` | skips the tip: stops trajectory_handler, places the closed robot on its side and runs trajectory_handler's roll steps; optional prop shell (not in trajectory_handler) |
| `lift.py` | setup only: holds the closed robot 3 cm up for 2.5 s so the shells close in the air, then drops it |
| `still.py` | setup only: zeroes the robot's velocity (ideal-ball test: a point contact has no torsional friction in ODE) |
| `model_variant.sh <name> <50 or 100> <flat, cap or ball> <dz_mm> <decay>` | builds a model copy with back-EMF joint damping, an effort clamp, a bottom cap or ideal sphere, the chassis mass raised and body angular decay (realistic re-run) |
| `make_cap.py <out.stl> [polar_deg]` | offline: the bottom-cap collision mesh for `model_variant.sh` (copy it to /tmp/cap.stl in the container) |
| `spin_decay.py` | setup check: spins the base at 2 rad/s and prints the yaw rate, to calibrate the decay |

External forces and set_model_state are used only to set up or reset an experiment, never to move the robot
during one (proposal §3 A).

Torque sensitivity (report §6.6): copy `models/`, point its includes at the copy, set the `effort` of
q3 and q4 in `shell_robot_bottom_leg.urdf.xacro`, and pass `model:=` to `init_gazebo.launch`. Check first that
the closed robot holds still at that level (`yaw_idle.py`): higher limits with too much damping oscillate.

Model variants for the tip study (report §6.6), each a copy of `models/` with its includes pointed at the copy:
mass centre raised: `chassis.urdf.xacro` inertial origin `0 0 0.051` (chassis mass 1.007 kg up 51 mm);
ideal ball: add to `base_chassis` a collision `<sphere radius="0.1681"/>` at `0 0 -0.0043` (outer shell sphere,
load carried by the body), then close, run `still.py` and test.

RL navigation (work package D, see rl/README.md):

| Script | What it measures |
|---|---|
| `cmd_probe.py [secs] [rest] [out.npz]` | with `gait_test.launch`: steady body velocity, 1 s noise, lag and stop drift for a list of `/cmd_vel` commands (ground truth) |
| `nav_compare.py <movebase or rl> <tasks.json> <out.jsonl> [rl_path] [first] [last]` | with `autonomous.launch auto_switch:=false use_imu:=false` or `rl_nav.launch`: fixed start/goal tasks, start placed with set_model_state (set-up only); success, time, first time within 0.25 m, path length, clearance, tilt |
| `movebase_tuned.sh` | after `autonomous.launch`: hexagon footprint r 0.30 m, inflation 0.45 m, goal 0.2 m with any yaw; restarts move_base |
| `joint_speed_log.py` | in the background, stop with SIGINT: max and 99th percentile joint speed per joint group and share of effort-saturated samples |
