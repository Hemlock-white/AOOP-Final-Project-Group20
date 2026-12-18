# Work package A: shell rolling, simulated sensors, autonomous pipeline

Branch: `adv/shell-sensors-nav` (from `main`).
Proposal: `../../../ShellBot_兩天進階提案.md`, sections 2 and 6.

## Files

| File | New / changed | Role | Talks to |
|---|---|---|---|
| `shellbot_pkg/models/sensors.urdf.xacro` | new | LiDAR + IMU links and Gazebo plugins | publishes `/scan`, `/imu` |
| `shellbot_pkg/models/shell_robot.urdf.xacro` | change (1 line) | include `sensors.urdf.xacro` | |
| `shellbot_pkg/src/shellbot_pkg/imu_monitor.py` | new node | `/imu` -> `/shell_state` (roll angle, rate, tilt, shake, settled) | trajectory_handler, mode_manager |
| `shellbot_pkg/src/shellbot_pkg/shell_roll.py` | new library | rolling gait as pure functions | imported by trajectory_handler |
| `shellbot_pkg/src/shellbot_pkg/trajectory_handler.py` | change | `mode == "shell"` calls `shell_roll.roll_step()`; subscribe `/shell_state` | |
| `shellbot_pkg/src/shellbot_pkg/mode_manager.py` | new node | stop -> morph -> wait settled -> go | `/cmd_vel_nav`, `/desired_mode`, `/shell_state` -> `/cmd_vel`, `/mode` |
| `nav_pkg/config/costmap_scan_params.yaml` | new | costmap obstacle source = `/scan` | move_base |
| `shellbot_pkg/launch/autonomous.launch` | new | whole pipeline in one command | |
| `shellbot_pkg/worlds/terrain_test.world` | new | four floor patches for speed measurement | |
| `shellbot_pkg/src/shellbot_pkg/measure_speed.py` | new node | fills `ml/speed_table.yaml` | Gazebo services, ground truth |
| `shellbot_pkg/test/test_shell_roll.py` | new | ROS-free checks for `shell_roll.py` | |

## Order of work and acceptance

1. **IMU** (1 h): `/imu` steady at rest (|g| ~ 9.8, rates ~ 0); yaw change matches Gazebo truth during teleop rotation.
2. **LiDAR** (2 h): a box that is not on the map appears in the costmap and `move_base` drives around it.
3. **Rolling** (max 6 h): from rest, straight roll >= 0.5 m on flat ground and stop; zero-command run does not move. Fallback after 6 h: planar-move plugin, results labelled "assumed".
4. **mode_manager + autonomous.launch**: one goal that needs walk -> shell -> walk finishes without manual input.
5. **measure_speed.py** on `terrain_test.world` -> `ml/speed_table.yaml`.
