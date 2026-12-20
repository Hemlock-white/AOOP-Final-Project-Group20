#!/usr/bin/env python3
"""Gait probe: close, roll forward for ROLL_S seconds, stop, stand up, open. Logs ground truth.
args: roll_s [direction]"""
import sys, math, rospy, numpy as np
from std_msgs.msg import String, Float64MultiArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_matrix, euler_from_quaternion
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
ROLL_S = float(sys.argv[1]); DIR = float(sys.argv[2]) if len(sys.argv) > 2 else 1.
st = {'odom': None, 'mode': None, 'shell': None}
rospy.init_node('gait_probe')
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('odom', m))
rospy.Subscriber('/mode_state', String, lambda m: st.__setitem__('mode', m.data))
rospy.Subscriber('/shell_state', Float64MultiArray, lambda m: st.__setitem__('shell', list(m.data)))
mode_pub = rospy.Publisher('/mode', String, queue_size=1, latch=True)
cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
rospy.wait_for_message('/base_pose_ground_truth', Odometry)
t0 = rospy.get_time()

def pose():
    m = st['odom']; p = m.pose.pose.position; q = m.pose.pose.orientation
    R = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
    g = R.T.dot([0, 0, -1.])                       # gravity in base_link
    tilt = math.degrees(math.acos(max(-1, min(1, -g[2]))))
    contact = None
    if tilt > 45:
        ga = math.atan2(g[1], g[0])
        d = [abs(k.wrap_angle(ga - (k.shell_heading(j) + k.IK_TO_BASE))) for j in range(6)]
        contact = int(np.argmin(d))
    return np.array([p.x, p.y, p.z]), tilt, contact, euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

def log(tag):
    p, tilt, c, yaw = pose()
    print('%6.1f %-8s mode=%-10s xyz=(%6.3f %6.3f %5.3f) tilt=%5.1f contact=%s yaw=%6.1f shell=%s' % (
        rospy.get_time() - t0, tag, st['mode'], p[0], p[1], p[2], tilt, c, math.degrees(yaw),
        None if st['shell'] is None else [round(v, 2) for v in st['shell']]), flush=True)

def run(tag, secs, cmd=0., until=None):
    r = rospy.Rate(10); t1 = rospy.get_time(); n = 0
    while not rospy.is_shutdown() and rospy.get_time() - t1 < secs:
        tw = Twist(); tw.linear.x = cmd; cmd_pub.publish(tw)
        if n % 10 == 0: log(tag)
        if until and until(): log(tag); return True
        n += 1; r.sleep()
    return False

run('start', 3)
mode_pub.publish(String('shell'))
ok = run('close', 150, until=lambda: st['mode'] == 'shell')
run('settle', 5)
p_closed, _, _, yaw_closed = pose()
print('CLOSED ok=%s at %s yaw %.1f, roll heading world %.1f deg' % (ok, np.round(p_closed, 3), math.degrees(yaw_closed),
      math.degrees(yaw_closed + k.roll_heading())), flush=True)
run('roll', ROLL_S, cmd=0.05 * DIR)
run('stop', 10)
p_end, _, c_end, _ = pose()
d = p_end[:2] - p_closed[:2]
h = yaw_closed + k.roll_heading()
print('ROLLED dist %.3f m, along roll heading %.3f m, sideways %.3f m, contact %s' % (
    np.linalg.norm(d), d.dot([math.cos(h), math.sin(h)]), d.dot([-math.sin(h), math.cos(h)]), c_end), flush=True)
mode_pub.publish(String('hexapod'))
ok = run('open', 150, until=lambda: st['mode'] == 'hexapod')
run('after', 8)
p, tilt, _, _ = pose()
print('OPENED ok=%s tilt %.1f z %.3f' % (ok, tilt, p[2]), flush=True)
