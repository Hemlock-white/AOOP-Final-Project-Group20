#!/usr/bin/env python3
"""Run fixed navigation tasks in Gazebo with move_base or rl_nav and log the outcome (work package D).

usage: nav_compare.py <movebase|rl> <tasks.json> <out.jsonl> [rl_path] [first_id] [last_id]

Needs autonomous.launch (auto_switch:=false: hexapod only) for movebase, or rl_nav.launch for rl.
Per task: the standing robot is placed at the start with set_model_state (set-up only, nothing moves
it during the run), waits 4 s, then gets the goal. Logged from Gazebo ground truth at 10 Hz:
time until the method reports done (move_base result / rl_nav 'reached') or timeout, path length,
final distance to goal, t_reach025 (first time within 0.25 m), minimum clearance of the body centre to occupied map cells (packaged map),
max tilt. success = method done and ground-truth distance < 0.30 m.
'contact' = minimum clearance < 0.27 m (the feet stand 0.27 m from the centre, so a leg reached a wall);
this is a proxy, Gazebo contacts are not logged.
"""
import json
import math
import sys
import time

import numpy as np
import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from gazebo_msgs.msg import ModelStates, ModelState
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import PoseStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String
from std_srvs.srv import Empty

state = {'pose': None, 'tilt': 0.0, 'rl': 'idle'}


def on_states(msg):
    if 'shellbot' in msg.name:
        p = msg.pose[msg.name.index('shellbot')]
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # tilt = angle between body z and world z
        zz = 1 - 2 * (q.x * q.x + q.y * q.y)
        state['pose'] = (p.position.x, p.position.y, yaw)
        state['tilt'] = math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def on_rl(msg):
    state['rl'] = msg.data


def place(set_state, x, y, yaw):
    ms = ModelState()
    ms.model_name = 'shellbot'
    ms.pose.position.x, ms.pose.position.y, ms.pose.position.z = x, y, 0.166
    ms.pose.orientation.z, ms.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    ms.reference_frame = 'world'
    set_state(ms)


def main():
    method, tasks_path, out_path = sys.argv[1], sys.argv[2], sys.argv[3]
    rl_path = sys.argv[4] if len(sys.argv) > 4 else '/opt/rl'
    first = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    last = int(sys.argv[6]) if len(sys.argv) > 6 else 10 ** 6
    sys.path.insert(0, rl_path)
    from shellbot_rl.maps import OccupancyMap
    m = OccupancyMap.packaged()
    tasks = [t for t in json.load(open(tasks_path)) if first <= t['id'] <= last]

    rospy.init_node('nav_compare')
    rospy.Subscriber('/gazebo/model_states', ModelStates, on_states, queue_size=1)
    rospy.Subscriber('/rl_nav/status', String, on_rl, queue_size=1)
    cmd = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    cmd_nav = rospy.Publisher('/cmd_vel_nav', Twist, queue_size=1)
    rl_goal = rospy.Publisher('/rl_nav/goal', PoseStamped, queue_size=1)
    rl_cancel = rospy.Publisher('/rl_nav/cancel', String, queue_size=1)
    rospy.wait_for_service('/gazebo/set_model_state')
    set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
    client = None
    clear = None
    if method == 'movebase':
        client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        client.wait_for_server(rospy.Duration(120))
        rospy.wait_for_service('/move_base/clear_costmaps')
        clear = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)
    while state['pose'] is None and not rospy.is_shutdown():
        rospy.sleep(0.1)
    rospy.sleep(5.0)

    out = open(out_path, 'a')
    for t in tasks:
        sx, sy, syaw = t['start']
        gx, gy = t['goal']
        # stop whatever runs, place the robot, settle
        if client:
            client.cancel_all_goals()
        rl_cancel.publish(String(data='cancel'))
        for _ in range(5):
            cmd.publish(Twist())
            cmd_nav.publish(Twist())
            rospy.sleep(0.2)
        rospy.sleep(2.0)   # let the current gait phase finish
        place(set_state, sx, sy, syaw)
        rospy.sleep(4.0)
        if clear:
            clear()
            rospy.sleep(1.0)
        p0 = state['pose']
        timeout = 120.0 + 4.0 * t["straight"] / 0.045
        t0 = rospy.get_time()
        w0 = time.time()
        if client:
            g = MoveBaseGoal()
            g.target_pose.header.frame_id = 'map'
            g.target_pose.header.stamp = rospy.Time.now()
            g.target_pose.pose.position.x, g.target_pose.pose.position.y = gx, gy
            yaw_g = math.atan2(gy - sy, gx - sx)
            g.target_pose.pose.orientation.z, g.target_pose.pose.orientation.w = math.sin(yaw_g / 2), math.cos(yaw_g / 2)
            client.send_goal(g)
        else:
            state['rl'] = 'active'
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.header.stamp = rospy.Time.now()
            ps.pose.position.x, ps.pose.position.y = gx, gy
            ps.pose.orientation.w = 1.0
            rl_goal.publish(ps)
        path, minclear, maxtilt = 0.0, float('inf'), 0.0
        t_reach = None   # first time the ground truth is within 0.25 m of the goal (same rule for both methods)
        last = state['pose']
        status = 'timeout'
        r = rospy.Rate(10)
        while not rospy.is_shutdown():
            r.sleep()
            p = state['pose']
            path += math.hypot(p[0] - last[0], p[1] - last[1])
            last = p
            minclear = min(minclear, m.clearance(p[0], p[1]))
            maxtilt = max(maxtilt, state['tilt'])
            el = rospy.get_time() - t0
            if t_reach is None and math.hypot(gx - p[0], gy - p[1]) < 0.25:
                t_reach = round(el, 1)
            if client:
                s = client.get_state()
                if s == GoalStatus.SUCCEEDED:
                    status = 'reached'
                elif s in (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.LOST):
                    status = 'aborted'
            elif state['rl'] == 'reached':
                status = 'reached'
            if status != 'timeout' or el > timeout or maxtilt > 45:
                if maxtilt > 45:
                    status = 'fell'
                break
        el = rospy.get_time() - t0
        p = state['pose']
        dist = math.hypot(gx - p[0], gy - p[1])
        rec = dict(t, method=method, status=status, success=bool(status == 'reached' and dist < 0.30),
                   time=round(el, 1), path=round(path, 3), final_dist=round(dist, 3),
                   min_clearance=round(float(minclear), 3), contact=bool(minclear < 0.27),
                   max_tilt=round(maxtilt, 1), t_reach025=t_reach, start_actual=[round(v, 3) for v in p0],
                   wall_s=round(time.time() - w0, 1), timeout=round(timeout, 1))
        out.write(json.dumps(rec) + '\n')
        out.flush()
        print(json.dumps(rec), flush=True)
    if client:
        client.cancel_all_goals()
    rl_cancel.publish(String(data='cancel'))
    cmd.publish(Twist())


if __name__ == '__main__':
    main()
