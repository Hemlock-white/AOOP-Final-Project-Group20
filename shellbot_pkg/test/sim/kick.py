#!/usr/bin/env python3
"""Kick experiment with trajectory_handler stopped. args: legs radial_mm opening_rad ramp_s hold_s
Logs tilt; reports max tilt, final tilt and the contact leg (sector facing gravity)."""
import sys, math, rospy, numpy as np, subprocess
from std_msgs.msg import Float64MultiArray, Float64
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_matrix
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
radial = float(sys.argv[2]); opening = float(sys.argv[3])
spec = []                                   # leg[:radial[:opening]], comma separated
for item in sys.argv[1].split(','):
    f = item.split(':'); spec.append((int(f[0]), float(f[1]) if len(f) > 1 else radial, float(f[2]) if len(f) > 2 else opening))
ramp = float(sys.argv[4]); hold = float(sys.argv[5])
subprocess.call(['rosnode', 'kill', '/trajectory_handler'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
st = {}
rospy.init_node('kick')
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
rospy.Subscriber('/actual_centers', Float64MultiArray, lambda m: st.__setitem__('a', m))
pp = rospy.Publisher('des_feet_position', Float64MultiArray, queue_size=1)
pv = rospy.Publisher('des_feet_velocity', Float64MultiArray, queue_size=1)
pc = rospy.Publisher('clik_index', Float64, queue_size=1)
rospy.sleep(1.)
if len(sys.argv) > 6 and sys.argv[6] == 'reset':      # reset only BETWEEN experiments: upright, at rest
    from gazebo_msgs.srv import SetModelState
    from gazebo_msgs.msg import ModelState
    def closed0(j): return [0., 0., k.shell_heading(j), 2 * math.pi]
    for _ in range(40):
        pp.publish(Float64MultiArray(data=sum([closed0(j) for j in range(6)], []))); pv.publish(Float64MultiArray(data=[0.] * 24)); pc.publish(Float64(1)); rospy.sleep(0.05)
    ms = ModelState(); ms.model_name = 'shellbot'; ms.pose.position.z = 0.25; ms.pose.orientation.w = 1.
    rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(ms)
    for _ in range(80):
        pp.publish(Float64MultiArray(data=sum([closed0(j) for j in range(6)], []))); pv.publish(Float64MultiArray(data=[0.] * 24)); pc.publish(Float64(1)); rospy.sleep(0.05)
def closed(j): return np.array([0., 0., k.shell_heading(j), 2 * math.pi])
def state():
    m = st['o']; q = m.pose.pose.orientation; p = m.pose.pose.position
    R = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]; g = R.T.dot([0, 0, -1.])
    tilt = math.degrees(math.acos(max(-1, min(1, -g[2]))))
    ga = math.atan2(g[1], g[0])
    c = int(np.argmin([abs(k.wrap_angle(ga - (k.shell_heading(j) + k.IK_TO_BASE))) for j in range(6)]))
    return tilt, c, math.degrees(ga), (p.x, p.y)
t0 = rospy.get_time(); r = rospy.Rate(20); n = 0; tmax = 0
total = 2 * ramp + hold + 4
while not rospy.is_shutdown():
    t = rospy.get_time() - t0
    if t > total: break
    if t < ramp: s = 0.5 - 0.5 * math.cos(math.pi * t / ramp)
    elif t < ramp + hold: s = 1.
    else: s = max(0., 0.5 + 0.5 * math.cos(math.pi * min(1, (t - ramp - hold) / ramp)))
    P = np.array([closed(j) for j in range(6)])
    for j, rj, oj in spec:
        h = P[j, 2]; P[j, 0] += s * rj * math.cos(h); P[j, 1] += s * rj * math.sin(h); P[j, 3] -= s * oj
    pp.publish(Float64MultiArray(data=list(P.flatten()))); pv.publish(Float64MultiArray(data=[0.] * 24)); pc.publish(Float64(1))
    tilt, c, ga, xy = state(); tmax = max(tmax, tilt)
    if n % 10 == 0: print('%5.1f s=%.2f tilt %5.1f contact %d gdir %6.1f' % (t, s, tilt, c, ga), flush=True)
    n += 1; r.sleep()
tilt, c, ga, xy = state()
print('RESULT legs=%s radial=%g opening=%g: max tilt %.1f, final tilt %.1f, contact %d, gravity dir (base) %.1f deg, xy %s' % (
    sys.argv[1], radial, opening, tmax, tilt, c, ga, np.round(xy, 3)), flush=True)
