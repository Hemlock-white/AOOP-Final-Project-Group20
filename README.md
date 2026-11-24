# ShellBot — Spherical-Hexapod Robot

A morphing robot that switches between **hexapod walking mode** and **spherical shell mode**.  
Built on **ROS Noetic + Gazebo 11**, running on **Python 3.8**.

> **Current status (2026-06):** Simulation only. Teleop and navigation-stack path planning work in RViz. The Gazebo robot receives joint commands and moves its legs, but full locomotion in Gazebo physics is not yet stable — the robot's body does not travel to the goal position. See [Known Limitations](#known-limitations).

---

## Table of Contents

1. [Understanding the Stack](#understanding-the-stack)
   - [Why Docker?](#why-docker)
   - [How the Pieces Fit Together](#how-the-pieces-fit-together)
   - [ROS Concepts for Newcomers](#ros-concepts-for-newcomers)
   - [Project Packages Explained](#project-packages-explained)
2. [Getting Started with Docker](#getting-started-with-docker)
   - [Prerequisites](#prerequisites)
   - [First-Time Setup](#first-time-setup)
   - [Docker Services Overview](#docker-services-overview)
   - [Running the Simulation](#running-the-simulation)
   - [Opening Extra Terminals Inside Docker](#opening-extra-terminals-inside-docker)
3. [Native Setup (Ubuntu 20.04 only)](#native-setup-ubuntu-2004-only)
4. [Launching the Simulation](#launching-the-simulation)
5. [Mode A — Keyboard Teleoperation](#mode-a--keyboard-teleoperation)
6. [Mode B — Autonomous Navigation (RViz 2D Nav Goal)](#mode-b--autonomous-navigation-rviz-2d-nav-goal)
7. [Conda Environment (RL / Numerical Work)](#conda-environment-rl--numerical-work)
8. [ROS Node Graph](#ros-node-graph)
9. [Project Structure](#project-structure)
10. [Known Limitations](#known-limitations)

---

## Understanding the Stack

### Why Docker?

This project requires **ROS Noetic**, which is officially supported only on **Ubuntu 20.04 LTS**. If you are running:

- **Windows** — ROS does not run natively on Windows.
- **Ubuntu 22.04 WSL2** — this is the current setup; ROS Noetic is not officially supported on 22.04.
- **macOS** — unsupported.

**Docker solves all of these** by packaging Ubuntu 20.04 + ROS Noetic into a container that runs on any host OS. Your source code stays on your host machine and is mounted into the container — you edit files normally, the container picks up changes immediately.

```
Your Machine (Windows 11)
└── WSL2 (Ubuntu 22.04)          ← your terminal, git, editors
    └── Docker Engine
        └── Container (Ubuntu 20.04)   ← ROS Noetic, Gazebo, catkin_make
            ├── /catkin_ws/src/shellbot_pkg   ← mounted from host
            ├── /catkin_ws/src/nav_pkg        ← mounted from host
            ├── /catkin_ws/build/             ← named Docker volume (cached)
            └── /catkin_ws/devel/             ← named Docker volume (cached)
```

### How the Pieces Fit Together

```
┌──────────────────────────────────────────────────────────────────┐
│  Docker Image: shellbot:noetic                                    │
│                                                                    │
│  Base OS: Ubuntu 20.04 (ros:noetic-robot)                         │
│                                                                    │
│  System Python 3.8 ─────────── used for all ROS nodes            │
│  ├── rospy, std_msgs, geometry_msgs, sensor_msgs                  │
│  ├── numpy 1.24, scipy 1.10, transforms3d                         │
│  └── catkin_make / catkin Python setup                            │
│                                                                    │
│  Miniconda ─────────────────── isolated from ROS Python           │
│  └── conda env "shellbot"                                         │
│      ├── numpy, scipy, matplotlib, sympy                          │
│      ├── gymnasium, stable-baselines3 (RL)                        │
│      └── jupyter, pytest, black                                   │
│                                                                    │
│  Catkin Workspace: /catkin_ws/                                    │
│  ├── src/                                                          │
│  │   ├── shellbot_pkg/    ← your code (volume-mounted)            │
│  │   └── nav_pkg/         ← your code (volume-mounted)            │
│  ├── build/               ← compiled artifacts (Docker volume)    │
│  └── devel/               ← generated headers & setup.bash        │
│      └── setup.bash       ← sourced on every shell start          │
└──────────────────────────────────────────────────────────────────┘
```

**Volume mounts** are the key: the `docker-compose.yml` maps `../shellbot_pkg` (on your Windows/WSL2 host) to `/catkin_ws/src/shellbot_pkg` (inside the container). When you save a Python file in VS Code on Windows, the container sees the change immediately — no copy, no rebuild of the Docker image.

The `build/` and `devel/` directories are stored in **named Docker volumes** (`shellbot_build`, `shellbot_devel`) so that `catkin_make` outputs persist across container restarts and are not lost when the container stops.

### ROS Concepts for Newcomers

**ROS (Robot Operating System)** is a middleware framework. It lets separate programs (called **nodes**) communicate by publishing and subscribing to named **topics**.

| Concept | What it is | Example in this project |
|---------|-----------|-------------------------|
| **Node** | One running process | `trajectory_handler.py`, `inverse_kinematic_server.py` |
| **Topic** | Named communication channel | `/cmd_vel`, `/joint_states`, `/des_feet_position` |
| **Message** | Data type sent over a topic | `Twist` (velocity), `JointState` (36 joint angles) |
| **Launch file** | XML file that starts multiple nodes at once | `simulation.launch` |
| **Package** | A folder with a `package.xml` and `CMakeLists.txt` | `shellbot_pkg`, `nav_pkg` |
| **catkin** | ROS's build system (wraps CMake) | `catkin_make` compiles everything |
| **roscore** | The central ROS name server — must always be running | Started automatically by `roslaunch` |
| **TF** | A tree of coordinate frame transforms | `map → odom → base_link → leg_links` |

**How a roslaunch works:** When you run `roslaunch shellbot_pkg simulation.launch`, ROS reads the XML file, starts `roscore` if not running, then spawns every `<node>` listed. Nodes find each other via `roscore`. When `roscore` dies, all nodes die.

**The workspace source step** (`source devel/setup.bash`) tells your shell where to find the compiled packages. Without it, `roslaunch shellbot_pkg ...` fails with "package not found". The Docker entrypoint does this automatically; in a native install you add it to `~/.bashrc`.

### Project Packages Explained

This project has two ROS packages:

#### `shellbot_pkg` — the robot itself

Contains all kinematics, control logic, robot description (URDF), and simulation launch files.

```
shellbot_pkg/
├── src/shellbot_pkg/              # Python source — all ROS nodes
│   ├── shellbot_kinematic_laws.py # Core math: FK, IK, Jacobians (D-H parameters)
│   ├── custom_iDynTree.py         # Low-level linear algebra helpers (DH, vectorize)
│   ├── inverse_kinematic_server.py# ROS node: CLIK loop at 20Hz → publishes 36 joint angles
│   ├── inverse_kinematic_server_RT.py  # Variant for real hardware (not used in sim)
│   ├── trajectory_handler.py      # ROS node: translates cmd_vel into foot trajectories
│   ├── gait_handler.py            # Older gait logic (not used in sim, kept for reference)
│   ├── teleop_key.py              # ROS node: curses keyboard → publishes cmd_vel
│   ├── odom_broadcaster.py        # ROS node: dead-reckoning odometry (integrates cmd_vel)
│   ├── dynamixel_driver.py        # Hardware driver for real Dynamixel servos (not used in sim)
│   └── ROS_connector.py           # Utility: single-topic subscriber helper
├── models/                        # URDF/Xacro robot description (joints, links, inertia)
├── meshes/                        # STL mesh files for visualization
├── launch/
│   ├── simulation.launch          # ← MAIN ENTRY POINT: starts everything
│   ├── teleop_key.launch          # Starts keyboard teleoperation node
│   ├── init_gazebo.launch         # Spawns Gazebo world + robot model
│   └── RT_simulation.launch       # Real-time hardware variant (experimental)
├── config/
│   ├── shellbot_control_simulated.yaml  # 36 joint PID controllers (p=10000, d=1)
│   ├── joint_states.yaml                # joint_state_controller config
│   └── motors_number_simulated.yaml     # sets /motors_number=36
├── msg/Pose.msg                   # Custom message: phi, theta, psi, x, y, z
├── Mathematica/                   # D-H derivation notebooks (mathematical source of truth)
└── setup.py                       # Tells catkin to install shellbot_pkg as a Python package
```

**Control loop data flow (hexapod walking mode):**

```
Keyboard / move_base
      │  /cmd_vel (Twist: linear.x, linear.y, angular.z)
      ▼
trajectory_handler.py   — converts velocity commands into desired foot positions
      │  /des_feet_position (Float64MultiArray: 6 legs × 3 coords = 18 floats)
      ▼
inverse_kinematic_server.py  — CLIK: Jacobian-based IK at 20 Hz
      │  /shellbot_legs_controller/command (36 joint angles)
      ▼
Gazebo ROS Control  — PID position controllers drive the physical joints
      │  /joint_states (36 actual joint angles, fed back to IK server)
      └► /gazebo/model_states (body pose, fed back to trajectory_handler for yaw PID)
```

#### `nav_pkg` — the navigation stack wrapper

Contains configuration and launch files for autonomous navigation. Does not contain custom Python code — it wires together standard ROS navigation packages.

```
nav_pkg/
├── launch/
│   ├── nav.launch        # Starts: map_server + fake_localization + move_base
│   └── init_pose.launch  # Publishes initial pose to /initialpose (seeds map→odom)
├── config/
│   ├── costmap_common_params.yaml    # Robot footprint, inflation radius, sensors
│   ├── global_costmap_params.yaml    # Global planner: frame, update rate
│   ├── local_costmap_params.yaml     # Local planner: window size, rolling
│   └── base_local_planner_params.yaml# Velocity limits, goal tolerances
├── maps/
│   ├── map.pgm           # Static occupancy grid image (white=free, black=obstacle)
│   └── map.yaml          # Map metadata: resolution, origin, thresholds
└── rviz/
    └── new_default.rviz  # RViz config with map, costmaps, robot model, nav goal tool
```

**TF tree** (coordinate frame chain):

```
map  ──[fake_localization]──►  odom  ──[odom_broadcaster]──►  base_link
                                                               └──[robot_state_publisher]──► all leg links
```

- `map → odom`: published by `fake_localization` based on `/initialpose` + odometry. This is the "localization" transform — how far the robot has moved in the known map.
- `odom → base_link`: published by `odom_broadcaster.py` by integrating `cmd_vel`. This is dead-reckoning odometry.
- `base_link → leg links`: published by `robot_state_publisher` from `/joint_states`. This is pure forward kinematics.

---

## Getting Started with Docker

### Prerequisites

On your **Windows host**, install:

1. **Docker Desktop for Windows** — [docker.com/products/docker-desktop](https://www.docker.com/products/docker-desktop)
   - In Docker Desktop settings → Resources → WSL Integration → enable for your Ubuntu 22.04 distro

2. **WSLg** — already included in Windows 11. This provides the display server that lets Gazebo and RViz render GUI windows from inside Docker. No extra configuration needed.

Verify in your Ubuntu 22.04 WSL2 terminal:

```bash
docker --version          # should print Docker version
echo $DISPLAY             # should print :0 or similar (WSLg)
```

### First-Time Setup

All commands below are run in your **Ubuntu 22.04 WSL2 terminal**.

```bash
# 1. Navigate to the project root (adjust path to match your Windows location)
cd /mnt/c/Users/user/Downloads/Topic-study

# 2. Build the Docker image  (~10-20 minutes, downloads ~3 GB)
docker build -t shellbot:noetic .

# 3. Verify the image was built
docker images | grep shellbot
```

The `docker build` step is a one-time operation. It:
- Starts from `ros:noetic-robot` (Ubuntu 20.04 + ROS Noetic base)
- Installs `ros-noetic-desktop-full` (adds Gazebo 11, RViz, MoveIt)
- Installs all required ROS control and navigation packages
- Installs Miniconda and creates the `shellbot` conda environment
- Installs numpy/scipy/transforms3d into the system Python for ROS nodes
- Runs `rosdep init && rosdep update`

### Docker Services Overview

The `docker/docker-compose.yml` defines four services:

| Service | Purpose | Command |
|---------|---------|---------|
| `roscore` | Standalone ROS master (rarely needed separately) | `docker compose up roscore` |
| `shellbot-dev` | Interactive development shell | `docker compose up shellbot-dev` |
| `shellbot-sim` | Launch full simulation directly | `docker compose up shellbot-sim` |
| `shellbot-train` | Run `rl_env/train.py` when present, or open the training shell | `docker compose -f docker/docker-compose.yml run --rm shellbot-train` |

**Most of the time you will use `shellbot-dev`** — it gives you a shell inside the container where you can run any `roslaunch`, `rostopic`, or `catkin_make` command.

### Running the Simulation

**Step 1 — Start the development container:**

```bash
# From the Topic-study/ directory:
cd /mnt/c/Users/user/Downloads/Topic-study
docker compose -f docker/docker-compose.yml up shellbot-dev
```

The entrypoint will auto-run `catkin_make` and source `devel/setup.bash`. You will see:

```
[entrypoint] Found shellbot_pkg, building catkin workspace...
...
[entrypoint] Build complete.
root@shellbot_dev:/catkin_ws#
```

**Step 2 — Launch the simulation (inside the container shell):**

```bash
roslaunch shellbot_pkg simulation.launch
```

This starts Gazebo and RViz. Both GUI windows will appear on your Windows desktop via WSLg.

Wait for the terminal to show:
```
inverse_kinematic_server is online.
trajectory_handler is online at rate 20Hz.
```

**Optional: launch without Gazebo GUI (faster, headless):**

```bash
roslaunch shellbot_pkg simulation.launch hide_gazebo:=true
```

### Opening Extra Terminals Inside Docker

For teleoperation or debugging you need additional terminals connected to the same container:

```bash
# In a new WSL2 terminal window — attach to the running container:
docker exec -it shellbot_dev bash

# Then inside, source the workspace manually (the entrypoint only runs once):
source /catkin_ws/devel/setup.bash

# Now you can run any ROS command:
roslaunch shellbot_pkg teleop_key.launch
# or
rostopic list
# or
rqt_graph
```

---

## Native Setup (Ubuntu 20.04 only)

> **Skip this section if you are using Docker.** This path requires Ubuntu 20.04 natively. It does **not** work on Ubuntu 22.04 without significant manual patching.

**Install ROS Noetic** — follow [wiki.ros.org/noetic/Installation/Ubuntu](http://wiki.ros.org/noetic/Installation/Ubuntu), then install extra packages:

```bash
sudo apt install \
  ros-noetic-ros-control \
  ros-noetic-ros-controllers \
  ros-noetic-controller-manager \
  ros-noetic-joint-state-controller \
  ros-noetic-position-controllers \
  ros-noetic-navigation \
  ros-noetic-move-base \
  ros-noetic-map-server \
  ros-noetic-fake-localization \
  ros-noetic-tf2-ros \
  ros-noetic-tf-conversions
```

**Create catkin workspace and build:**

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

# Either clone or symlink the project packages:
ln -s /path/to/Topic-study/shellbot_pkg .
ln -s /path/to/Topic-study/nav_pkg .

cd ~/catkin_ws
catkin_make

# Source the workspace (add to ~/.bashrc for persistence):
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## Launching the Simulation

Whether inside Docker or natively, the launch command is the same:

```bash
roslaunch shellbot_pkg simulation.launch
```

What this starts:

| Component | Role |
|-----------|------|
| Gazebo 11 | Physics simulator — renders 3-D world, drives joint PID controllers |
| RViz | Visualization — shows robot model, map, costmaps, planned paths |
| `map_server` | Publishes the static occupancy grid map from `nav_pkg/maps/map.yaml` |
| `fake_localization` | Publishes `map→odom` TF based on `/initialpose` and `/odom` |
| `init_pose` | One-shot node: publishes initial robot pose to seed `fake_localization` |
| `move_base` | Navigation stack — receives 2D goals, produces `cmd_vel` |
| `controller_manager` | Spawns 36 joint PID position controllers inside Gazebo |
| `inverse_kinematic_server.py` | CLIK IK loop — converts foot targets to 36 joint angles at 20 Hz |
| `trajectory_handler.py` | Converts `cmd_vel` + mode into desired foot position trajectories |
| `odom_broadcaster.py` | Integrates `cmd_vel` into dead-reckoning odometry, publishes `odom→base_link` TF |

---

## Mode A — Keyboard Teleoperation

Open a **second terminal** (inside Docker: `docker exec -it shellbot_dev bash && source /catkin_ws/devel/setup.bash`):

```bash
roslaunch shellbot_pkg teleop_key.launch
```

A curses GUI will appear. The robot starts in **HEXAPOD MODE**.

### Hexapod Mode Keys

| Key (numpad) | Action |
|---|---|
| `8` | Walk forward (+) |
| `2` | Walk backward (−) |
| `4` | Strafe left |
| `6` | Strafe right |
| `7` | Rotate counter-clockwise |
| `9` | Rotate clockwise |
| `5` | **Stop all motion** |
| `+` | Raise upper shell |
| `−` | Lower upper shell |
| `3` | Open upper legs outward |
| `.` | Close upper legs inward |
| **`0`** | **Trigger shell-close (→ SHELL MODE)** |

Pose control (adjust body angle while standing):

| Key | Effect |
|---|---|
| `w` / `s` | +/− pitch |
| `q` / `e` | +/− yaw |
| `a` / `d` | +/− roll |
| `↑` / `↓` | Raise / lower body height |
| `←` / `→` | Shift body left / right |

### Shell Mode Keys

| Key (numpad) | Action |
|---|---|
| **`1`** | **Trigger hexapod-open (→ HEXAPOD MODE)** |

> **Note:** Shell rolling control is not yet implemented. In shell mode the robot holds a static closed position.

### Velocity display

The curses screen shows live `forward / lateral / rotation` velocity percentages (range −1 to +1, where ±1 = maximum allowed speed).  
Each keypress increments/decrements by **5%**.

---

## Mode B — Autonomous Navigation (RViz 2D Nav Goal)

The navigation stack is already running inside `simulation.launch`. No extra nodes needed.

### Step-by-step

**1. Confirm the simulation is running** (both Gazebo and RViz windows are open).

**2. Check the RViz panel** — you should see:
- The static map (grey/white occupancy grid)
- The `shellbot` robot model at the origin
- `Global Costmap` and `Local Costmap` overlays

**3. Verify topics are alive** (in a second terminal inside the container):

```bash
source /catkin_ws/devel/setup.bash

# Map is being published
rostopic echo /map --once

# move_base is ready
rostopic echo /move_base/status --once

# cmd_vel is wired (should show zeros when idle)
rostopic echo /cmd_vel
```

**4. Set a navigation goal in RViz:**

In the RViz toolbar, click **"2D Nav Goal"** (the green arrow icon), then click-and-drag on the map to set the goal position and heading.

RViz publishes to `/move_base_simple/goal`.

**5. Observe:**
- In RViz: the global path (green) and local path (blue/red) will appear; the robot model follows the planned path.
- In Gazebo: the robot's legs animate (CLIK joint commands are sent), but the rigid-body does not physically translate to the goal — see [Known Limitations](#known-limitations).

**6. Cancel a goal:**

```bash
rostopic pub /move_base/cancel actionlib_msgs/GoalID "{}" --once
```

### Manual topic commands (without RViz)

```bash
rostopic pub /move_base_simple/goal geometry_msgs/PoseStamped \
  "{ header: { frame_id: 'map' },
     pose: { position: { x: 1.0, y: 0.0, z: 0.0 },
             orientation: { w: 1.0 } } }" --once
```

### Navigation stack parameters

| File | Description |
|------|-------------|
| `nav_pkg/config/costmap_common_params.yaml` | Footprint, inflation radius |
| `nav_pkg/config/global_costmap_params.yaml` | Global planner frame, update rate |
| `nav_pkg/config/local_costmap_params.yaml` | Local planner window size |
| `nav_pkg/config/base_local_planner_params.yaml` | Velocity limits, sim time |

Key velocity limits currently set:

```yaml
max_vel_x: 0.1 m/s
max_rotational_vel: 0.5 rad/s
holonomic_robot: true
xy_goal_tolerance: 0.1 m
```

---

## Conda Environment (RL / Numerical Work)

The `environment.yml` file defines a conda environment named `shellbot` with:

- Python 3.8, numpy, scipy, matplotlib, sympy
- `gymnasium` + `stable-baselines3` for reinforcement learning
- `pinocchio` (Pinocchio rigid-body dynamics)
- Jupyter, pytest, black

**This environment is NOT for running ROS nodes.** It is for:
- Standalone kinematic analysis scripts
- RL training (when the RL environment is implemented)
- Jupyter notebooks for math exploration

The conda env is **pre-installed inside the Docker image** at `/opt/miniconda/envs/shellbot`.

**Use it inside the container:**

```bash
# Inside the running Docker container:
conda activate shellbot
python scripts/my_analysis.py
jupyter notebook --ip=0.0.0.0 --no-browser
```

**Or install locally in WSL2 (for offline editing without Docker):**

```bash
# In Ubuntu 22.04 WSL2 — install Miniconda first if needed
conda env create -f /mnt/c/Users/user/Downloads/Topic-study/environment.yml
conda activate shellbot
```

> Note: the conda env cannot call `rospy` or subscribe to ROS topics from WSL2 22.04 directly. For ROS integration, use the Docker container.

---

## ROS Node Graph

```
[teleop_key.py]
      │ /cmd_vel (Twist)
      │ /mode (String)
      │ /des_pose (Pose)
      │ /up_coord (Float64MultiArray)
      ▼
[trajectory_handler.py] ◄── /gazebo/model_states (yaw feedback for PID)
      │  ◄── /actual_feet  (Float64MultiArray 18)
      │  ◄── /actual_upper (Float64MultiArray  3)
      │ /des_feet_position  (Float64MultiArray 18)
      │ /des_feet_velocity  (Float64MultiArray 18)
      │ /des_upper_positions(Float64MultiArray  2)
      │ /theta1             (Float64)
      │ /clik_index         (Float64)
      ▼
[inverse_kinematic_server.py] ◄── /joint_states (JointState 36)
      │ /shellbot_legs_controller/command (Float64MultiArray 36)
      ▼
[Gazebo ROS Control — 36 joint position controllers]
      │ /actual_feet  (Float64MultiArray 18) ──► trajectory_handler
      │ /actual_upper (Float64MultiArray  3) ──► trajectory_handler

[move_base] ──► /cmd_vel ──► trajectory_handler   (navigation mode)
[map_server] ──► /map
[fake_localization] ──► /tf (map→odom)
[odom_broadcaster] ──► /odom, /tf (odom→base_link)
```

**Useful debugging commands:**

```bash
# See all active topics
rostopic list

# Watch cmd_vel in real time
rostopic echo /cmd_vel

# View the TF tree visually
rosrun rqt_tf_tree rqt_tf_tree

# View the full node/topic graph
rqt_graph

# Check TF is broadcasting correctly
rosrun tf tf_echo map base_link
```

---

## Project Structure

```
Topic-study/
├── shellbot_pkg/                  # Main ROS package (robot kinematics & control)
│   ├── src/shellbot_pkg/
│   │   ├── shellbot_kinematic_laws.py   # FK, IK, Jacobian — mathematical core
│   │   ├── custom_iDynTree.py           # DH forward kinematics, matrix helpers
│   │   ├── inverse_kinematic_server.py  # CLIK IK node (20 Hz, 36 joints)
│   │   ├── inverse_kinematic_server_RT.py # HW variant (real robot, not used in sim)
│   │   ├── trajectory_handler.py        # Gait + mode-switch + yaw PID node
│   │   ├── gait_handler.py              # Older gait node (not launched, kept for reference)
│   │   ├── teleop_key.py                # Curses keyboard teleoperation
│   │   ├── odom_broadcaster.py          # Dead-reckoning odometry
│   │   ├── dynamixel_driver.py          # Real-hardware servo driver (not used in sim)
│   │   └── ROS_connector.py             # Utility: single-topic subscriber
│   ├── models/                    # URDF/Xacro robot description
│   ├── meshes/                    # STL mesh files
│   ├── launch/
│   │   ├── simulation.launch      # ← main entry point
│   │   ├── teleop_key.launch      # ← teleoperation entry point
│   │   ├── init_gazebo.launch     # Gazebo world + robot spawner
│   │   └── RT_simulation.launch   # Real-time variant (experimental)
│   ├── config/                    # Controller & joint YAML configs
│   ├── msg/Pose.msg               # Custom ROS message (phi,theta,psi,x,y,z)
│   ├── Mathematica/               # D-H & Jacobian derivation notebooks
│   └── setup.py                   # catkin Python package install config
│
├── nav_pkg/                       # Navigation wrapper package
│   ├── launch/
│   │   ├── nav.launch             # move_base + fake_localization + map_server
│   │   └── init_pose.launch       # Seeds fake_localization with initial pose
│   ├── config/                    # Costmap & planner parameters
│   ├── maps/                      # map.pgm + map.yaml (static occupancy grid)
│   └── rviz/                      # RViz configuration files
│
├── scripts/
│   └── archive/                   # Deprecated scripts (kept for reference)
│       ├── #trajectory_handler - old.py
│       ├── #trajectory_handler - pid.py
│       ├── #trajectory_handler - yaw_bar_feedback.py
│       ├── inverse_kinematic_server-old.py
│       └── inverse_kinematic_server-yaw_bar_feedback.py
│
├── docs/
│   └── ARCHITECTURE.md            # Deep-dive: control loops, TF tree, Mermaid diagrams
│
├── Dockerfile                     # Builds shellbot:noetic image (Ubuntu 20.04 + ROS)
├── docker/
│   ├── docker-compose.yml         # 4 services: roscore, dev, sim, train
│   └── entrypoint.sh              # Auto catkin_make + source on container start
├── environment.yml                # Conda env: Python 3.8, numpy, RL packages
├── .gitignore                     # Excludes __pycache__, build/, devel/, .conda/
└── PROJECT_STATUS.md              # Audit: completed work, missing modules, known bugs
```

---

## Known Limitations

### Navigation: RViz shows motion, Gazebo does not

**Root cause:** The navigation stack sends `cmd_vel` → `trajectory_handler` → CLIK → Gazebo joint controllers correctly, but the robot's legs cannot generate enough friction/force against the Gazebo ground plane to propel the chassis. The robot body stays in place while the legs step in place.

**Workaround (for RViz-only verification):** The planned path and robot model pose in RViz are updated correctly by `fake_localization` + dead-reckoning odometry. This is sufficient to verify the path planner logic.

**Fix path (planned):** Tune Gazebo friction coefficients in the URDF, and validate the CLIK convergence speed matches the gait step time.

### Shell mode: no rolling

The robot can close into a sphere (numpad `0`), but no rolling trajectory is implemented. The shell holds a static joint configuration. Rolling control is on the roadmap.

### Odometry drift

`odom_broadcaster.py` uses `cmd_vel` dead-reckoning only — no IMU, no contact sensors. For long navigation runs, the `map→odom` transform will drift.

### `gait_handler.py` is deprecated

The file `shellbot_pkg/src/shellbot_pkg/gait_handler.py` is an older version. It is **not launched** by any current launch file. `trajectory_handler.py` is the active implementation.
