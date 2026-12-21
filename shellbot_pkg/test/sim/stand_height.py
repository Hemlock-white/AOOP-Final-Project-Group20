#!/usr/bin/env python3
"""Standing body height at given x positions (set-up: set_model_state, then settle). For the soft-ground
calibration: sink = z(hard) - z(soft). args: x1 [x2 ...] [--settle s]"""
import sys, rospy
from gazebo_msgs.msg import ModelStates, ModelState
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Twist
args = rospy.myargv()[1:]
settle = 6.
if '--settle' in args:
    i = args.index('--settle'); settle = float(args[i + 1]); del args[i:i + 2]
rospy.init_node('stand_height')
z = {}
def cb(m):
    if 'shellbot' in m.name:
        p = m.pose[m.name.index('shellbot')].position; z['p'] = (p.x, p.y, p.z)
rospy.Subscriber('/gazebo/model_states', ModelStates, cb)
cmd = rospy.Publisher('cmd_vel', Twist, queue_size=1)
rospy.wait_for_service('/gazebo/set_model_state')
srv = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
rospy.sleep(1.)
for _ in range(10): cmd.publish(Twist()); rospy.sleep(0.1)
for x in map(float, args):
    s = ModelState(); s.model_name = 'shellbot'; s.pose.position.x = x; s.pose.position.z = 0.166
    s.pose.orientation.w = 1.; s.reference_frame = 'world'; srv(s)
    rospy.sleep(settle)
    zs = []
    for _ in range(20): zs.append(z['p'][2]); rospy.sleep(0.05)
    print('STAND x %.2f: body z %.4f m (min %.4f max %.4f)' % (x, sum(zs) / len(zs), min(zs), max(zs)), flush=True)
