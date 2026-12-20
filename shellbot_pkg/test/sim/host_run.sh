#!/bin/bash
# WSL host side. host_run.sh <name> <model> <setup: 0 none | 1 close | 3 close+still> <cmd>
# Restarts the container $C (default sb_cap), launches gait_test.launch headless with /tmp/models_<model> (built by
# model_variant.sh inside the container) and the extra launch args in $LA, closes the robot, runs <cmd> in test/sim
# with effort_log.py and fold_log.py in the background. Log: $OUT/exp_<name>.log (default doc/adv/cap_runs).
# The caller stops the container when its batch is done.
C=${C:-sb_cap}; H=$(cd "$(dirname "$0")" && pwd); OUT=${OUT:-$H/../../../doc/adv/cap_runs}
D="/mnt/c/Program Files/Docker/Docker/resources/bin/docker.exe"
dk() { "$D" exec $C bash -lc 'export ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311; source /opt/ros/noetic/setup.bash; source /catkin_ws/devel/setup.bash; export PYTHONPATH=$PYTHONPATH:/usr/lib/python3/dist-packages; '"$*"; }
case $2 in *100*) L="1.765 1.471";; *) L="0.882 0.736";; esac
"$D" restart -t 1 $C >/dev/null; sleep 3
dk "nohup roslaunch shellbot_pkg gait_test.launch model:=/tmp/models_$2/shell_robot.urdf.xacro $LA > /tmp/exp.sim.log 2>&1 &"
for i in $(seq 1 40); do sleep 5; if timeout 4 "$D" exec $C bash -lc 'source /opt/ros/noetic/setup.bash; export ROS_MASTER_URI=http://localhost:11311; rostopic echo -n1 /actual_centers/data' >/dev/null 2>&1; then break; fi; done; sleep 3
S=/catkin_ws/src/shellbot_pkg/test/sim
[ "$3" != 0 ] && dk "timeout 150 python3 $S/close_only.py 2>/dev/null | tail -1" > /dev/null
[ "$3" = 3 ] && dk "python3 $S/still.py 2>/dev/null" > $OUT/setup_$1.log
dk "cd $S; python3 effort_log.py $L > /tmp/eff.log 2>/dev/null & EP=\$!; python3 fold_log.py > /tmp/fold.log 2>/dev/null & FP=\$!; sleep 1; timeout 400 bash -c '$4' 2>/dev/null; kill \$EP \$FP; sleep 1.5; cat /tmp/eff.log; cat /tmp/fold.log" > $OUT/exp_$1.log
echo "== $1 ($2 $LA)"; grep -hE "RESULT|EFFORT|FOLD (max|final)|STILL" $OUT/exp_$1.log $OUT/setup_$1.log 2>/dev/null
