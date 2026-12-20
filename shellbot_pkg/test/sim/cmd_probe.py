#!/usr/bin/env python3
"""Measure the hexapod's response to /cmd_vel (work package D, RL surrogate).

Run with gait_test.launch up (flat world). For each command segment the script
publishes /cmd_vel at 20 Hz for `secs`, then zero for `rest` seconds, and logs
the Gazebo ground-truth pose of the model. Per segment it prints the steady-state
body-frame velocity (vx, vy, wz, averaged over whole gait cycles after the first
cycle), its standard deviation over 1 s windows, and the lag (time from the
command until the speed along the commanded axis passes 63 % of steady state).

usage: cmd_probe.py [secs] [rest] [out.npz]
"""
import sys
import math
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates

SEGMENTS = [  # (vx, vy, wz)
    (0.05, 0.0, 0.0),
    (0.03, 0.0, 0.0),
    (0.06, 0.0, 0.0),
    (-0.05, 0.0, 0.0),
    (0.0, 0.035, 0.0),
    (0.0, -0.05, 0.0),
    (0.0, 0.0, 0.15),
    (0.0, 0.0, 0.30),
    (0.0, 0.0, -0.22),
    (0.05, 0.0, 0.15),
    (0.03, 0.0, 0.10),
    (0.04, 0.03, 0.0),
]

pose = None


def on_states(msg):
    global pose
    if 'shellbot' in msg.name:
        p = msg.pose[msg.name.index('shellbot')]
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pose = (p.position.x, p.position.y, yaw)


def body_vel(t, x, y, yaw, t0, t1):
    """mean body-frame velocity between t0 and t1 (displacement / time)."""
    i0 = np.searchsorted(t, t0)
    i1 = min(np.searchsorted(t, t1), len(t) - 1)
    dt = t[i1] - t[i0]
    if dt <= 0:
        return np.zeros(3)
    dx, dy = x[i1] - x[i0], y[i1] - y[i0]
    ym = math.atan2(math.sin(yaw[i0]) + math.sin(yaw[i1]), math.cos(yaw[i0]) + math.cos(yaw[i1]))
    dyaw = math.atan2(math.sin(yaw[i1] - yaw[i0]), math.cos(yaw[i1] - yaw[i0]))
    # unwrap yaw over the window for large turns
    yw = np.unwrap(yaw[i0:i1 + 1])
    dyaw = yw[-1] - yw[0]
    c, s = math.cos(ym), math.sin(ym)
    return np.array([(c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, dyaw / dt])


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    rest = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    out = sys.argv[3] if len(sys.argv) > 3 else None
    rospy.init_node('cmd_probe')
    pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
    rospy.Subscriber('/gazebo/model_states', ModelStates, on_states, queue_size=1)
    while pose is None and not rospy.is_shutdown():
        rospy.sleep(0.1)
    rospy.sleep(3.0)  # let the robot settle
    rate = rospy.Rate(20)
    log = []  # t, x, y, yaw, cmd idx
    marks = []
    for k, (vx, vy, wz) in enumerate(SEGMENTS):
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = vx, vy, wz
        t_start = rospy.get_time()
        marks.append(t_start)
        while rospy.get_time() - t_start < secs and not rospy.is_shutdown():
            pub.publish(tw)
            log.append((rospy.get_time(), pose[0], pose[1], pose[2], k))
            rate.sleep()
        t_stop = rospy.get_time()
        while rospy.get_time() - t_stop < rest and not rospy.is_shutdown():
            pub.publish(Twist())
            log.append((rospy.get_time(), pose[0], pose[1], pose[2], -1 - k))
            rate.sleep()
    a = np.array(log)
    t, x, y, yaw = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    print('cmd_vx cmd_vy cmd_wz | vx vy wz (steady) | std1s vx vy wz | lag_s | stop_drift_m stop_dyaw_deg')
    rows = []
    for k, (vx, vy, wz) in enumerate(SEGMENTS):
        t0 = marks[k]
        # steady state: from 2 s (one full gait cycle) to the end, whole cycles
        n_cyc = int((secs - 2.0) // 2.0)
        v = body_vel(t, x, y, yaw, t0 + 2.0, t0 + 2.0 + 2.0 * n_cyc)
        w1 = np.array([body_vel(t, x, y, yaw, t0 + 2.0 + j, t0 + 3.0 + j) for j in range(int(secs - 3))])
        std = w1.std(axis=0) if len(w1) else np.zeros(3)
        axis = int(np.argmax(np.abs([vx, vy, wz])))
        target = v[axis]
        lag = float('nan')
        for j in np.arange(0.0, secs - 0.5, 0.1):
            vv = body_vel(t, x, y, yaw, t0, t0 + j + 0.5)  # cumulative mean from start
            # instantaneous over 0.5 s windows
            vi = body_vel(t, x, y, yaw, t0 + j, t0 + j + 0.5)
            if abs(target) > 1e-4 and vi[axis] / target > 0.63:
                lag = j + 0.25
                break
        ts = t0 + secs
        i0 = np.searchsorted(t, ts)
        i1 = min(np.searchsorted(t, ts + rest), len(t) - 1)
        drift = math.hypot(x[i1] - x[i0], y[i1] - y[i0])
        dyaw = math.degrees(np.unwrap(yaw[i0:i1 + 1])[-1] - yaw[i0])
        rows.append([vx, vy, wz, *v, *std, lag, drift, dyaw])
        print('%6.3f %6.3f %6.3f | %7.4f %7.4f %7.4f | %6.4f %6.4f %6.4f | %4.2f | %5.3f %6.2f' % tuple(rows[-1]))
    if out:
        np.savez(out, log=a, rows=np.array(rows), segments=np.array(SEGMENTS), secs=secs, rest=rest)
        print('saved', out)


if __name__ == '__main__':
    main()
