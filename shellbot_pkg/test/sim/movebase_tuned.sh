#!/usr/bin/env bash
# "Tuned" move_base variant for the RL comparison (work package D). Run after autonomous.launch is up:
# it changes parameters on the parameter server and restarts only the move_base node (same remap as
# autonomous.launch); nav_pkg's files are not changed.
#   footprint: hexagon of radius 0.30 m (feet at 0.27 m + stride) instead of the 0.8 m square + 0.05 padding
#   inflation radius 0.45 m (was 0.5)
#   goal: xy tolerance 0.20 m (was 0.10), final yaw ignored (yaw tolerance pi; was 0.05 rad)
set -e
FP='[[0.30,0.0],[0.15,0.26],[-0.15,0.26],[-0.30,0.0],[-0.15,-0.26],[0.15,-0.26]]'
rosnode kill /move_base || true
sleep 2
for cm in global_costmap local_costmap; do
  rosparam set /move_base/$cm/footprint "$FP"
  rosparam set /move_base/$cm/footprint_padding 0.02
  rosparam set /move_base/$cm/inflation_radius 0.45
  rosparam set /move_base/$cm/inflation_layer/inflation_radius 0.45
done
rosparam set /move_base/TrajectoryPlannerROS/xy_goal_tolerance 0.2
rosparam set /move_base/TrajectoryPlannerROS/yaw_goal_tolerance 3.14
nohup rosrun move_base move_base __name:=move_base cmd_vel:=cmd_vel_nav > /tmp/move_base_tuned.log 2>&1 &
sleep 15
for cm in global_costmap local_costmap; do
  echo "$cm: $(rosparam get /move_base/$cm/footprint) inflation $(rosparam get /move_base/$cm/inflation_layer/inflation_radius)"
done
echo "goal tol: $(rosparam get /move_base/TrajectoryPlannerROS/xy_goal_tolerance) $(rosparam get /move_base/TrajectoryPlannerROS/yaw_goal_tolerance)"
rosnode list | grep move_base
