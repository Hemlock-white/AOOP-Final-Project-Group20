#!/bin/bash
# stiffen.sh <p> [d]: sets the PID p (and d) of all lower-shell joints q_b_*_* through dynamic_reconfigure (run after
# closing). With model_variant.sh lock it makes the idealised latch stiff (sag ~ load / p).
for l in 1 2 3 4 5 6; do for k in 1 2 3 4; do
  rosrun dynamic_reconfigure dynparam set /shellbot_legs_controller/q_b_${l}_${k}/pid "{p: $1, d: ${2:-0.1}}" >/dev/null 2>&1 &
done; done; wait
rosrun dynamic_reconfigure dynparam get /shellbot_legs_controller/q_b_3_3/pid 2>/dev/null | grep -o "'p': [0-9.]*"
