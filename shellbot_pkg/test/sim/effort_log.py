#!/usr/bin/env python3
"""Logs lower q3/q4 effort saturation and joint speed while saturated. args: L3 L4 (effort limits, N m)"""
import sys, rospy, signal
from sensor_msgs.msg import JointState
L = {3: float(sys.argv[1]), 4: float(sys.argv[2])}
st = {'n': 0, 'sat': {3: 0, 4: 0}, 'vsat': {3: 0., 4: 0.}, 'emax': {3: 0., 4: 0.}}
def cb(m):
    st['n'] += 1
    for n, v, e in zip(m.name, m.velocity, m.effort):
        if n.startswith('q_b_') and n[-1] in '34':
            j = int(n[-1]); st['emax'][j] = max(st['emax'][j], abs(e))
            if abs(e) >= 0.95 * L[j]:
                st['sat'][j] += 1; st['vsat'][j] = max(st['vsat'][j], abs(v))
rospy.init_node('effort_log', disable_signals=True)
rospy.Subscriber('/joint_states', JointState, cb)
def out(*_):
    n = max(st['n'], 1)
    print('EFFORT q3 limit %.2f max %.2f sat %.1f%% of joint-samples, max |v| while sat %.2f rad/s | q4 limit %.2f max %.2f sat %.1f%%, max |v| while sat %.2f' % (
        L[3], st['emax'][3], 100. * st['sat'][3] / (6 * n), st['vsat'][3], L[4], st['emax'][4], 100. * st['sat'][4] / (6 * n), st['vsat'][4]), flush=True)
    sys.exit(0)
signal.signal(signal.SIGTERM, out); signal.signal(signal.SIGINT, out)
while True: rospy.sleep(0.5)
