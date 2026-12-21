#!/usr/bin/env python3
"""Speed and failures of each gait style on one terrain world (session B, style speed table).

Run inside the container with gait_test.launch already running on the world to test:
    measure_styles.py --terrain rough --styles fast,normal,steady,careful --repeats 3 --out /tmp/rough.json

Per run: stop, put the robot upright at the start (set_model_state, set-up only, never during the walk),
select the style on /gait_style, wait until it is active and the body height has settled, then command
the style's nominal speed straight ahead (+x) on /cmd_vel. The walk ends when the body has advanced
--dist m, on a fall (tilt > 45 deg), when stuck (< 5 cm progress in 15 s) or at --timeout.

Recorded per run: progress, mean speed (start-up included) and terrain speed (from --meas-from m of progress,
where the body centre reaches the patch edge in the terrain worlds, to the end),
lateral drift, yaw change, max tilt, outcome; lower-leg joints q1..q4: share of samples at >= 95 % of the
effort limit, max |joint speed| while saturated and overall (Gazebo clips effort but has no torque-speed
curve, so a saturated joint can turn faster than a real AX-12A/18A: 6.2/10.2 rad/s unloaded).
"""
import argparse
import json
import math
import sys
import time

import rospy
from geometry_msgs.msg import Twist, Pose, Quaternion
from std_msgs.msg import String, Float64MultiArray
from sensor_msgs.msg import JointState
from gazebo_msgs.msg import ModelStates, ModelState
from gazebo_msgs.srv import SetModelState, SetModelConfiguration
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion, quaternion_from_euler

import os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'shellbot_pkg'))
import gait_styles  # noqa: E402

# effort limits of the repo model (half stall): q1 q2 q4 AX-12A, q3 AX-18A
EFFORT = {'1': 0.736, '2': 0.736, '3': 0.882, '4': 0.736}
NOLOAD = {'1': 6.2, '2': 6.2, '3': 10.2, '4': 6.2}   # rad/s unloaded, datasheet (AX-12A 59 rpm, AX-18A 97 rpm)
FALL_TILT = 45.
STUCK_WINDOW, STUCK_MIN = 15., 0.05


class Probe(object):
    def __init__(self):
        self.pose = None
        self.style = None
        self.js = None
        self.reset_joints()
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.on_states, queue_size=1)
        rospy.Subscriber('gait_style_state', String, self.on_style)
        rospy.Subscriber('/joint_states', JointState, self.on_joints, queue_size=5)
        rospy.Subscriber('clik_qdot_peak', Float64MultiArray, self.on_qdot, queue_size=5)
        self.cmd = rospy.Publisher('cmd_vel', Twist, queue_size=1)
        self.style_pub = rospy.Publisher('gait_style', String, queue_size=1, latch=True)
        rospy.wait_for_service('/gazebo/set_model_state')
        self.set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        self.set_config = rospy.ServiceProxy('/gazebo/set_model_configuration', SetModelConfiguration)
        self.pause = rospy.ServiceProxy('/gazebo/pause_physics', Empty)
        self.unpause = rospy.ServiceProxy('/gazebo/unpause_physics', Empty)
        self.jpos = {}

    def on_states(self, m):
        if 'shellbot' in m.name:
            p = m.pose[m.name.index('shellbot')]
            r, pt, y = euler_from_quaternion([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
            tilt = math.degrees(math.acos(max(-1., min(1., math.cos(r) * math.cos(pt)))))
            self.pose = (p.position.x, p.position.y, p.position.z, y, tilt)

    def on_style(self, m):
        self.style = m.data

    def reset_joints(self):
        self.jn = 0
        self.sat = {j: 0 for j in EFFORT}
        self.vsat = {j: 0. for j in EFFORT}
        self.vmax = {j: 0. for j in EFFORT}
        self.over = {j: 0 for j in EFFORT}     # samples above the unloaded datasheet speed
        self.qmax = {j: 0. for j in EFFORT}
        self.qdot_peaks = []                   # CLIK commanded joint-rate peak (over legs) per IK cycle
        self.recording = False

    def on_qdot(self, m):
        if self.recording and m.data:
            self.qdot_peaks.append(max(m.data))

    def on_joints(self, m):
        self.jpos = dict(zip(m.name, m.position))
        if not self.recording:
            return
        self.jn += 1
        for n, v, e in zip(m.name, m.velocity, m.effort):
            if not n.startswith('q_b_'):
                continue
            j = n[-1]
            if j not in EFFORT:
                continue
            self.vmax[j] = max(self.vmax[j], abs(v))
            self.qmax[j] = max(self.qmax[j], abs(self.jpos[n]))
            if abs(v) > NOLOAD[j]:
                self.over[j] += 1
            if abs(e) >= 0.95 * EFFORT[j]:
                self.sat[j] += 1
                self.vsat[j] = max(self.vsat[j], abs(v))

    def joint_summary(self):
        n = max(6 * self.jn, 1)
        q = sorted(self.qdot_peaks) or [0.]
        clik = {'clik_qdot_p50': round(q[len(q) // 2], 2), 'clik_qdot_p99': round(q[int(0.99 * (len(q) - 1))], 2),
                'clik_qdot_max': round(q[-1], 2), 'clik_qdot_over6_pct': round(100. * sum(v > 6. for v in q) / len(q), 2)}
        return dict(clik, **{('q%s' % j): {'sat_pct': round(100. * self.sat[j] / n, 2), 'vmax_sat': round(self.vsat[j], 2),
                              'vmax': round(self.vmax[j], 2), 'over_noload_pct': round(100. * self.over[j] / n, 2),
                              'qmax': round(self.qmax[j], 2)}
                for j in sorted(EFFORT)})

    def stop(self, secs):
        t_end = rospy.get_time() + secs              # sim time
        while rospy.get_time() < t_end and not rospy.is_shutdown():
            self.cmd.publish(Twist())
            rospy.sleep(0.1)

    def legs_wound_up(self):
        """True if a lower-leg joint is far from any walking pose (the CLIK diverged and folded a leg)."""
        return any(abs(p) > 2.0 for n, p in self.jpos.items() if n.startswith('q_b_') and n[-1] in '23')

    def reset_joints_and_place(self, x, y, z, yaw):
        """set-up only: physics paused, every joint back to the URDF zero (= standing pose), robot upright."""
        names = sorted(self.jpos)
        self.pause()
        self.set_config('shellbot', 'robot_description', names, [0.] * len(names))
        self.place(x, y, z, yaw)
        self.unpause()

    def place(self, x, y, z, yaw):
        st = ModelState()
        st.model_name = 'shellbot'
        st.pose = Pose()
        st.pose.position.x, st.pose.position.y, st.pose.position.z = x, y, z
        st.pose.orientation = Quaternion(*quaternion_from_euler(0, 0, yaw))
        st.reference_frame = 'world'
        self.set_state(st)


def run_once(pr, style, request, args, y0):
    pr.stop(2.0)                                   # stand (rest pose) before the reset
    for _ in range(5):
        pr.reset_joints_and_place(args.x0, y0, args.z0, 0.)   # set-up only
        pr.stop(2.0)
        if not pr.legs_wound_up():
            break
    pr.place(args.x0, y0, args.z0, 0.)
    pr.style_pub.publish(String(data=request))
    t0 = time.time()
    while pr.style != style.name and time.time() - t0 < 10:
        pr.stop(0.2)
    pr.stop(1.0 + abs(style.body_dz_mm) / 20. + 2.0)   # body height ramp (20 mm/s) and settle
    if pr.pose is None:
        raise RuntimeError('no model state')
    x0, y0, _, yaw0, _ = pr.pose
    v = args.speed if args.speed else style.nominal_speed
    msg = Twist(); msg.linear.x = v
    pr.reset_joints(); pr.recording = True
    t_start = rospy.get_time()
    hist = []                                       # (t, x)
    t_steady = None
    outcome, max_tilt = 'timeout', 0.
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        pr.cmd.publish(msg)
        t = rospy.get_time() - t_start
        x, y, z, yaw, tilt = pr.pose
        prog = x - x0
        max_tilt = max(max_tilt, tilt)
        hist.append((t, prog))
        if t_steady is None and prog >= args.meas_from:
            t_steady = t
        if tilt > FALL_TILT:
            outcome = 'fall'; break
        if pr.legs_wound_up():
            outcome = 'ik_fold'; break
        if prog >= args.dist:
            outcome = 'done'; break
        old = [p for (tt, p) in hist if tt <= t - STUCK_WINDOW]
        if old and prog - old[-1] < STUCK_MIN:
            outcome = 'stuck'; break
        if t >= args.timeout:
            break
        rate.sleep()
    pr.recording = False
    t_end = rospy.get_time() - t_start
    pr.stop(1.0)
    x, y, z, yaw, tilt = pr.pose
    prog = hist[-1][1]
    res = {
        'style': style.name, 'cmd': v, 'outcome': outcome, 'time': round(t_end, 2), 'progress': round(prog, 3),
        'speed_mean': round(prog / t_end, 4) if t_end > 0 else 0.,
        'speed_terrain': (round((prog - args.meas_from) / (t_end - t_steady), 4)
                          if t_steady is not None and t_end - t_steady > 1. else None),
        'terrain_m': round(max(0., prog - args.meas_from), 3),
        'lateral': round(y - y0, 3), 'yaw_change_deg': round(math.degrees((yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi), 1),
        'max_tilt_deg': round(max_tilt, 1), 'final_tilt_deg': round(tilt, 1),
        'joints': pr.joint_summary(),
    }
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--terrain', default='smooth')
    ap.add_argument('--styles', default=','.join(gait_styles.STYLE_ORDER))
    ap.add_argument('--repeats', type=int, default=3)
    ap.add_argument('--dist', type=float, default=2.0)
    ap.add_argument('--timeout', type=float, default=100.)
    ap.add_argument('--meas-from', type=float, default=0.40, help='progress where the terrain speed timing starts')
    ap.add_argument('--speed', type=float, default=0., help='override the style nominal speed')
    ap.add_argument('--x0', type=float, default=0.); ap.add_argument('--y0', type=float, default=0.)
    ap.add_argument('--z0', type=float, default=0.166)
    ap.add_argument('--y-offsets', default='0', help='start y per repeat, cycled (e.g. 0,-0.3,0.3): other paths')
    ap.add_argument('--out', default='')
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('measure_styles')
    pr = Probe()
    t0 = time.time()
    while pr.pose is None and time.time() - t0 < 30:
        rospy.sleep(0.2)
    results = []
    for entry in args.styles.split(','):             # name or name:key=val:key=val (tuning)
        words = entry.split(':')
        name, request = words[0], ' '.join(words)
        style = gait_styles.STYLES[name]
        if len(words) > 1:
            style = style.with_changes(**dict(w.split('=', 1) for w in words[1:]))
        for k in range(args.repeats):
            ys = [float(v) for v in args.y_offsets.split(',')]
            y0 = args.y0 + ys[k % len(ys)]
            r = run_once(pr, style, request, args, y0)
            r['y0'] = y0
            r['request'] = request
            r['terrain'], r['repeat'] = args.terrain, k
            results.append(r)
            j = r['joints']
            print('RUN %s %s #%d: %s prog %.2f m in %.1f s, v %.4f (terrain %s) lat %+.3f yaw %+.1f tilt max %.1f | '
                  'sat%% q1 %.1f q2 %.1f q3 %.1f q4 %.1f | vmax q1 %.1f q2 %.1f q3 %.1f q4 %.1f | clik qdot p99 %.1f max %.1f' % (
                      args.terrain, name, k, r['outcome'], r['progress'], r['time'], r['speed_mean'],
                      r['speed_terrain'], r['lateral'], r['yaw_change_deg'], r['max_tilt_deg'],
                      j['q1']['sat_pct'], j['q2']['sat_pct'], j['q3']['sat_pct'], j['q4']['sat_pct'],
                      j['q1']['vmax'], j['q2']['vmax'], j['q3']['vmax'], j['q4']['vmax'],
                      j['clik_qdot_p99'], j['clik_qdot_max']), flush=True)
            if args.out:
                with open(args.out, 'w') as f:
                    json.dump(results, f, indent=1)
    pr.stop(1.0)


if __name__ == '__main__':
    main()
