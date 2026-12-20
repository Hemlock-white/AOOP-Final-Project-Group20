#!/usr/bin/env python3
"""Setup only: hold the closed robot 3 cm up (level, same yaw) for 2.5 s so the shells can close fully in the
air, then let it drop onto its bottom. Needed with the rounded bottom: the closing sequence presses the shells
into the ground because it ends at the old (flat-bottom) height."""
import rospy, math
from gazebo_msgs.srv import SetModelState, GetModelState
from gazebo_msgs.msg import ModelState
from tf.transformations import euler_from_quaternion, quaternion_from_euler
rospy.init_node('lift')
get = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState); put = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
s = get('shellbot', 'world'); p = s.pose.position; q = s.pose.orientation
yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
ms = ModelState(); ms.model_name = 'shellbot'; ms.pose.position.x, ms.pose.position.y, ms.pose.position.z = p.x, p.y, p.z + 0.03
ms.pose.orientation.x, ms.pose.orientation.y, ms.pose.orientation.z, ms.pose.orientation.w = quaternion_from_euler(0, 0, yaw)
t0 = rospy.get_time(); r = rospy.Rate(100)
while rospy.get_time() - t0 < 2.5: put(ms); r.sleep()
rospy.sleep(3.)
s = get('shellbot', 'world'); q = s.pose.orientation
e = euler_from_quaternion([q.x, q.y, q.z, q.w])
print('LIFTED and dropped: z %.4f (was %.4f), tilt %.1f deg' % (s.pose.position.z, p.z, math.degrees(math.acos(max(-1, min(1, math.cos(e[0]) * math.cos(e[1])))))), flush=True)
