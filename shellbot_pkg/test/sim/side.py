#!/usr/bin/env python3
"""Measurement only: place the closed robot at a given tilt (towards contact leg 2) and release it. args: tilt_deg secs"""
import sys, math, rospy, numpy as np, subprocess
from std_msgs.msg import Float64MultiArray, Float64
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState
from tf.transformations import quaternion_matrix, quaternion_about_axis
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
tilt0 = math.radians(float(sys.argv[1])); secs = float(sys.argv[2])
subprocess.call(['rosnode', 'kill', '/trajectory_handler'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
st = {}
rospy.init_node('side')
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
pp = rospy.Publisher('des_feet_position', Float64MultiArray, queue_size=1)
pv = rospy.Publisher('des_feet_velocity', Float64MultiArray, queue_size=1)
pc = rospy.Publisher('clik_index', Float64, queue_size=1)
rospy.sleep(1.)
P = sum([[0., 0., k.shell_heading(j), 2 * math.pi] for j in range(6)], [])
def hold():
    pp.publish(Float64MultiArray(data=P)); pv.publish(Float64MultiArray(data=[0.] * 24)); pc.publish(Float64(1))
for _ in range(20): hold(); rospy.sleep(0.05)
h = k.shell_heading(2) + k.IK_TO_BASE                       # contact direction in base_link (yaw 0 placement)
axis = [-math.sin(h), math.cos(h), 0.]                       # tilt so that this direction goes down
q = quaternion_about_axis(tilt0, axis)
ms = ModelState(); ms.model_name = 'shellbot'; ms.pose.position.z = 0.19
ms.pose.orientation.x, ms.pose.orientation.y, ms.pose.orientation.z, ms.pose.orientation.w = q
rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(ms)
t0 = rospy.get_time(); n = 0
while rospy.get_time() - t0 < secs:
    hold()
    if n % 10 == 0:
        o = st['o'].pose.pose; qq = o.orientation; R = quaternion_matrix([qq.x, qq.y, qq.z, qq.w])
        print('%4.1f tilt %5.1f z %.3f' % (rospy.get_time() - t0, math.degrees(math.acos(min(1, R[2, 2]))), o.position.z), flush=True)
    n += 1; rospy.sleep(0.05)
