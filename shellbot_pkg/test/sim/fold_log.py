#!/usr/bin/env python3
"""Run in the background around a test (like effort_log.py), stop with SIGINT/SIGTERM. Logs, at 10 Hz, the tilt and
for every lower shell how far q3 / q4 are from their closed values (read at start, robot closed and upright) and
the commanded-minus-measured q3 / q4 (/shellbot_legs_controller/command), and on exit prints per shell the largest
deflection, the tilt at which it first exceeded 0.1 rad, and the final state. Shows whether a lower shell is pushed
out of its closed pose (folds), and the largest change of any joint (q1/q2, upper shells) at the end under the robot's weight, and whether the IK command follows it.
args: [period_s, default 0.1]"""
import sys, math, signal, rospy, numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_matrix
rospy.init_node('fold_log', disable_signals=True)
dt = float(sys.argv[1]) if len(sys.argv) > 1 else 0.1
names = ['q_b_%d_%d' % (l, j) for l in range(1, 7) for j in (3, 4)]
st = {}
rospy.Subscriber('/joint_states', JointState, lambda m: st.__setitem__('js', dict(zip(m.name, m.position))))
rospy.Subscriber('/shellbot_legs_controller/command', Float64MultiArray, lambda m: st.__setitem__('cmd', m.data))
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
while not rospy.is_shutdown() and not all(k in st for k in ('js', 'o')): rospy.sleep(0.05)
def tilt():
    q = st['o'].pose.pose.orientation; R = quaternion_matrix([q.x, q.y, q.z, q.w])
    return math.degrees(math.acos(max(-1, min(1, R[2, 2]))))
q0 = np.array([st['js'][n] for n in names]).reshape(6, 2)
print('closed q3/q4: %s' % ' '.join('L%d %.3f/%.3f' % (l + 1, *q0[l]) for l in range(6)), flush=True)
allnames = sorted(n for n in st['js'] if n.startswith('q_')); a0 = np.array([st['js'][n] for n in allnames])
first = [None] * 6; mx = np.zeros((6, 2)); run = [True]
def stop(*_): run[0] = False
signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop)
t0 = rospy.get_time(); n = 0
while run[0] and not rospy.is_shutdown():
    q = np.array([st['js'][nm] for nm in names]).reshape(6, 2); d = q - q0; tl = tilt()
    mx = np.maximum(mx, np.abs(d))
    for l in range(6):
        if first[l] is None and np.abs(d[l]).max() > 0.1: first[l] = (rospy.get_time() - t0, tl)
    if 'cmd' in st:
        c = np.array(st['cmd'][:24]).reshape(6, 4)[:, 2:]; e = c - q
    else:
        e = np.zeros((6, 2))
    if n % max(1, int(round(0.5 / dt))) == 0:
        print('%6.1f tilt %5.1f | dq3/dq4 %s | cmd-q %s' % (rospy.get_time() - t0, tl,
              ' '.join('%+.2f/%+.2f' % tuple(x) for x in d), ' '.join('%+.2f/%+.2f' % tuple(x) for x in e)), flush=True)
    n += 1; rospy.sleep(dt)
print('FOLD max |dq3|/|dq4| per shell: %s' % ' '.join('L%d %.2f/%.2f' % (l + 1, *mx[l]) for l in range(6)), flush=True)
print('FOLD first >0.1 rad (t s, tilt deg): %s' % ' '.join('L%d %s' % (l + 1, '-' if f is None else '%.1f@%.1f' % f) for l, f in enumerate(first)), flush=True)
allq = np.array([st['js'][nm] for nm in allnames]); da = allq - a0; big = np.argsort(-np.abs(da))[:6]
print('FOLD largest final change of any joint: %s' % ' '.join('%s %+.3f' % (allnames[i], da[i]) for i in big), flush=True)
print('FOLD final dq3/dq4: %s, tilt %.1f' % (' '.join('L%d %+.2f/%+.2f' % (l + 1, *d[l]) for l in range(6)), tl), flush=True)
