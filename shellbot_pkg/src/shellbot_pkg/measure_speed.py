#!/usr/bin/env python3
"""Speed measurement node: fills ml/speed_table.yaml from Gazebo.

Usage (inside the container, simulation running in terrain_test.world)
    rosrun shellbot_pkg measure_speed.py _mode:=hexapod _terrain:=smooth \
        _speed:=0.05 _duration:=12 _repeats:=3

For each repeat
    1. teleport the robot to the start of the chosen floor patch
       (/gazebo/set_model_state)
    2. publish /desired_mode, wait for shell_state.settled
       -> the waiting time is one T_morph sample
    3. publish the forward command for `duration` seconds
    4. read /base_pose_ground_truth at start and end -> speed [m/s]
    5. (shell) also integrate shell_state.roll_rate * radius -> slip ratio
       (hexapod) record shell_state.shake

Prints one YAML block; paste it into ml/speed_table.yaml.
"""

import rospy

# TODO: imports (Twist, Odometry, String, Float64MultiArray, SetModelState)

TERRAIN_START = {
    # terrain name -> (x, y) of the patch start in terrain_test.world
    'smooth': (0.0, 0.0),
    'slippery': (0.0, 1.5),
    'draggy': (0.0, 3.0),
    'bumpy': (0.0, 4.5),
}


def run_once(mode, terrain, speed, duration):
    """Return dict(speed=..., morph_time=..., slip=..., shake=...)."""
    raise NotImplementedError


def main():
    rospy.init_node('measure_speed')
    # TODO: read params, loop repeats, average, print YAML
    raise NotImplementedError


if __name__ == '__main__':
    main()
