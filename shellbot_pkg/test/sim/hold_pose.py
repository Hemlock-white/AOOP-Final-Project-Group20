#!/usr/bin/env python3
"""Experiment holder (trajectory_handler stopped). Holds the closed lower shells, optionally opens the
upper shells by phi deg and one lower shell as a prop, optionally places the robot at a tilt and logs it.
args: phi_deg prop(leg:radial_mm:opening_rad | -) ramp_s secs [tilt_deg toward_leg]
The closed upper target is read from /des_upper_positions before trajectory_handler is stopped."""
import sys, math, subprocess, rospy, numpy as np
from std_msgs.msg import Float64MultiArray, Float64
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_matrix, quaternion_about_axis
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
phi = math.radians(float(sys.argv[1])); prop = sys.argv[2]; ramp = float(sys.argv[3]); secs = float(sys.argv[4])
tilt = math.radians(float(sys.argv[5])) if len(sys.argv) > 5 else None
toward = int(sys.argv[6]) if len(sys.argv) > 6 else 2
rospy.init_node('hold_pose')
up0 = rospy.wait_for_message('/des_upper_positions', Float64MultiArray, timeout=10).data   # closed [z, theta]
subprocess.call(['rosnode', 'kill', '/trajectory_handler'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
st = {}
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
pp = rospy.Publisher('des_feet_position', Float64MultiArray, queue_size=1)
pv = rospy.Publisher('des_feet_velocity', Float64MultiArray, queue_size=1)
pc = rospy.Publisher('clik_index', Float64, queue_size=1)
pu = rospy.Publisher('des_upper_positions', Float64MultiArray, queue_size=1)
rospy.sleep(1.)
pj = None
if prop != '-':
    f = prop.split(':'); pj = (int(f[0]), float(f[1]), float(f[2]))
def tilt_now():
    q = st['o'].pose.pose.orientation; R = quaternion_matrix([q.x, q.y, q.z, q.w])
    return math.degrees(math.acos(max(-1, min(1, R[2, 2]))))
def command(s):
    P = np.array([[0., 0., k.shell_heading(j), 2 * math.pi] for j in range(6)])
    if pj:
        j, rj, oj = pj; h = P[j, 2]
        P[j, 0] += s * rj * math.cos(h); P[j, 1] += s * rj * math.sin(h); P[j, 3] -= s * oj
    th = up0[1] + s * phi
    z = up0[0] + k.radius / 2 * math.tan(th - math.pi / 2) - k.radius / 2 * math.tan(up0[1] - math.pi / 2)
    pp.publish(Float64MultiArray(data=list(P.flatten()))); pv.publish(Float64MultiArray(data=[0.] * 24))
    pc.publish(Float64(1)); pu.publish(Float64MultiArray(data=[z, th]))
t0 = rospy.get_time()
while rospy.get_time() - t0 < ramp:
    command(0.5 - 0.5 * math.cos(math.pi * (rospy.get_time() - t0) / ramp)); rospy.sleep(0.05)
for _ in range(40): command(1.); rospy.sleep(0.05)
print('READY phi %.0f prop %s upright tilt %.1f' % (math.degrees(phi), prop, tilt_now()), flush=True)
if tilt is not None:
    from gazebo_msgs.srv import SetModelState
    from gazebo_msgs.msg import ModelState
    h = k.shell_heading(toward) + k.IK_TO_BASE
    q = quaternion_about_axis(tilt, [-math.sin(h), math.cos(h), 0.])
    ms = ModelState(); ms.model_name = 'shellbot'; ms.pose.position.z = 0.20
    ms.pose.orientation.x, ms.pose.orientation.y, ms.pose.orientation.z, ms.pose.orientation.w = q
    rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(ms)
t1 = rospy.get_time(); n = 0; tl = []
while rospy.get_time() - t1 < secs:
    command(1.)
    if n % 10 == 0:
        tl.append(tilt_now()); print('%5.1f tilt %5.1f' % (rospy.get_time() - t1, tl[-1]), flush=True)
    n += 1; rospy.sleep(0.05)
print('RESULT phi %.0f prop %s tilt0 %s: final tilt %.1f, min after 1 s %.1f' % (math.degrees(phi), prop,
      None if tilt is None else '%.0f' % math.degrees(tilt), tl[-1], min(tl[2:]) if len(tl) > 2 else tl[-1]), flush=True)
