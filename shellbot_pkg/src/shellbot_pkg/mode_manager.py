#!/usr/bin/env python3
"""Mode manager node: the one place that decides walking vs rolling.

Why it exists
    move_base only knows /cmd_vel. trajectory_handler only knows /cmd_vel
    and /mode. Something must (1) stop the robot before a morph, (2) send
    /mode, (3) wait until the morph is really finished, (4) let velocity
    commands through again. Doing that inside move_base or the gait loop
    would tangle them; this node keeps it in one small state machine.

Graph position
    move_base   --/cmd_vel_nav-->  mode_manager  --/cmd_vel-->  trajectory_handler
    planner/IL  --/desired_mode--> mode_manager  --/mode----->  trajectory_handler
    imu_monitor --/shell_state---> mode_manager  (settled flag)

    autonomous.launch remaps move_base's cmd_vel to cmd_vel_nav.

States
    WALK -> (desired shell)  -> STOPPING -> MORPHING -> ROLL
    ROLL -> (desired hexapod)-> STOPPING -> MORPHING -> WALK
    In STOPPING / MORPHING the output /cmd_vel is zero.
    MORPHING ends when shell_state.settled == 1 for the new mode, or after
    MORPH_TIMEOUT (then log a warning: that is a failed morph).
"""

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, String

STOP_TIME = 1.0        # [s] zero velocity before asking for a morph
MORPH_TIMEOUT = 40.0   # [s] give up waiting for "settled"
ROLL_SPEED_SCALE = 1.0  # cmd_vel scale in ROLL (shell has its own top speed)


class ModeManager:
    def __init__(self):
        self.state = 'WALK'
        self.cmd_pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
        self.mode_pub = rospy.Publisher('mode', String, queue_size=1, latch=True)
        rospy.Subscriber('cmd_vel_nav', Twist, self.on_nav_cmd)
        rospy.Subscriber('desired_mode', String, self.on_desired_mode)
        rospy.Subscriber('shell_state', Float64MultiArray, self.on_shell_state)
        # TODO: timestamps, last nav command, settled flag

    def on_nav_cmd(self, msg):
        """Forward (or zero) the planner's command depending on self.state."""
        # TODO
        pass

    def on_desired_mode(self, msg):
        """msg.data in {'hexapod', 'shell'}; start STOPPING if it differs."""
        # TODO
        pass

    def on_shell_state(self, msg):
        # TODO: remember msg.data[4] (settled)
        pass

    def update(self):
        """Advance the state machine once (called at 20 Hz)."""
        # TODO
        pass


if __name__ == '__main__':
    rospy.init_node('mode_manager')
    node = ModeManager()
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        node.update()
        rate.sleep()
