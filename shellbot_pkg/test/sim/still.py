#!/usr/bin/env python3
"""Setup only: zero the robot's velocity (keep its pose) for 1 s, then wait 3 s. With the ideal-ball collision the
closed robot keeps spinning after closing because a point contact has no torsional friction in ODE."""
import rospy, math
from gazebo_msgs.srv import SetModelState, GetModelState
from gazebo_msgs.msg import ModelState
rospy.init_node('still')
get = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState); put = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
t0 = rospy.get_time()
while rospy.get_time() - t0 < 1.:
    s = get('shellbot', 'world'); ms = ModelState(); ms.model_name = 'shellbot'; ms.pose = s.pose; put(ms); rospy.sleep(0.01)
rospy.sleep(3.)
s = get('shellbot', 'world'); print('STILL wz %.3f rad/s' % s.twist.angular.z, flush=True)
