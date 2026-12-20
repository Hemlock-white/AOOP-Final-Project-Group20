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

External forces and set_model_state are used only to set up or reset an experiment, never to move the robot
during one (proposal §3 A).
