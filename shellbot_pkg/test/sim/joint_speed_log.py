#!/usr/bin/env python3
"""Joint speed and effort saturation of all joints while something runs (stop with SIGINT/SIGTERM).

Prints per joint group (q_<leg type>_<joint>): max |velocity|, 99th percentile |velocity| and the share of
samples with |effort| >= 0.95 * limit (limits from robot_description). Compare with the real servos:
AX-12A ~6.2 rad/s, AX-18A ~10.2 rad/s unloaded (Gazebo has no torque-speed curve).
"""
import re
import signal
import sys

import numpy as np
import rospy
from sensor_msgs.msg import JointState

vel, eff, names = [], [], None


def cb(m):
    global names
    names = list(m.name)
    vel.append(np.abs(m.velocity))
    eff.append(np.abs(m.effort))


def out(*_):
    if not vel:
        print('no samples')
        sys.exit(0)
    desc = rospy.get_param('/robot_description', '')
    lim = {}
    for j in names:
        mm = re.search(r'<joint name="%s"[^>]*>.*?<limit[^>]*effort="([0-9.eE+-]+)"' % re.escape(j), desc, re.S)
        lim[j] = float(mm.group(1)) if mm else float('inf')
    V, E = np.array(vel), np.array(eff)
    groups = {}
    for k, j in enumerate(names):
        g = re.sub(r'_\d+$', '', j) if j.count('_') >= 3 else j
        groups.setdefault(g, []).append(k)
    print('%d samples' % len(V))
    for g, ks in sorted(groups.items()):
        v = V[:, ks]
        sat = np.mean(E[:, ks] >= 0.95 * np.array([lim[names[k]] for k in ks]))
        print('%-10s max|v| %.2f  p99 %.2f rad/s  effort-saturated %.1f%%' % (g, v.max(), np.percentile(v, 99), 100 * sat))
    sys.exit(0)


rospy.init_node('joint_speed_log', disable_signals=True)
rospy.Subscriber('/joint_states', JointState, cb, queue_size=50)
signal.signal(signal.SIGTERM, out)
signal.signal(signal.SIGINT, out)
while True:
    rospy.sleep(0.5)
