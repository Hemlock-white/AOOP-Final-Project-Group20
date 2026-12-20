#!/usr/bin/env python3
"""Setup check: gives the base 2 rad/s about the vertical and prints its yaw rate for 4 s, to calibrate the
angular velocity decay of model_variant.sh."""
import rospy, math
from gazebo_msgs.srv import SetModelState, GetModelState
from gazebo_msgs.msg import ModelState
rospy.init_node('spin'); get = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState); put = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
s = get('shellbot', 'world'); ms = ModelState(); ms.model_name = 'shellbot'; ms.pose = s.pose; ms.twist.angular.z = 2.0; put(ms)
t0 = rospy.get_time()
for k in range(4):
    rospy.sleep(1.0); s = get('shellbot', 'world'); print('t %.1f wz %.3f' % (rospy.get_time() - t0, s.twist.angular.z), flush=True)
