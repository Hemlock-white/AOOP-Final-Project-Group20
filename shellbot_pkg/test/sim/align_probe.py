#!/usr/bin/env python3
"""ALIGNING check: send a move_base goal and log, in the map frame, how well the rolling
direction (base yaw + roll_heading) matches the path heading at each mode_manager state.
  err: path heading - rolling direction. What matters once the robot is closed (ROLL).
  aim: error against what ALIGNING steers to, path heading - roll_heading - MORPH_YAW - yaw.
       ALIGNING aims MORPH_YAW short of the path because closing turns the body by about
       that much, so during ALIGNING aim should go to ~0 while err stays near -MORPH_YAW.
args: x y timeout_s [start_yaw_deg]"""
import sys, math, rospy, actionlib, tf2_ros
import numpy as np
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
from shellbot_pkg.mode_manager import MORPH_YAW
x, y, limit = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
rospy.init_node('align_probe')
st = {'state': '?', 'plan': None}
rospy.Subscriber('/mode_manager/state', String, lambda m: st.__setitem__('state', m.data))
rospy.Subscriber('/move_base/NavfnROS/plan', Path, lambda m: st.__setitem__('plan', m) if m.poses else None)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf)
c = actionlib.SimpleActionClient('move_base', MoveBaseAction); c.wait_for_server()
g = MoveBaseGoal(); g.target_pose.header.frame_id = 'map'; g.target_pose.header.stamp = rospy.Time.now()
g.target_pose.pose.position.x = x; g.target_pose.pose.position.y = y; g.target_pose.pose.orientation.w = 1
if len(sys.argv) > 4:      # experiment set-up only: turn the standing robot to a start yaw before the goal
    from gazebo_msgs.srv import SetModelState
    from gazebo_msgs.msg import ModelState, ModelStates
    from tf.transformations import quaternion_from_euler
    m = rospy.wait_for_message('/gazebo/model_states', ModelStates)
    p0 = m.pose[m.name.index('shellbot')]
    ms = ModelState(); ms.model_name = 'shellbot'; ms.pose.position = p0.position; ms.pose.position.z += 0.005
    qq = quaternion_from_euler(0, 0, math.radians(float(sys.argv[4])))
    ms.pose.orientation.x, ms.pose.orientation.y, ms.pose.orientation.z, ms.pose.orientation.w = qq
    rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(ms); rospy.sleep(4.)
    print('start yaw set to', sys.argv[4], flush=True)
rospy.sleep(2.); c.send_goal(g); t0 = rospy.get_time(); last = None; frozen = None
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi
def sample():
    t = buf.lookup_transform('map', 'base_link', rospy.Time(0), rospy.Duration(1.))
    p = t.transform.translation; q = t.transform.rotation
    yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
    head = None
    if st['plan'] is not None:
        pts = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in st['plan'].poses])
        i = int(np.argmin(np.hypot(*(pts - [p.x, p.y]).T)))
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(pts[i:], axis=0).T))]
        j = i + int(np.searchsorted(d, 0.5)); j = min(j, len(pts) - 1)
        if j > i: head = math.atan2(pts[j, 1] - p.y, pts[j, 0] - p.x)
    return (p.x, p.y), yaw, head
while not rospy.is_shutdown() and rospy.get_time() - t0 < limit:
    rospy.sleep(0.5)
    try: (px, py), yaw, head = sample()
    except Exception: continue
    roll_dir = wrap(yaw + k.roll_heading())
    if st['state'] in ('STOPPING', 'MORPHING', 'ROLL') and frozen is None: frozen = head   # path heading when closing starts
    ref = frozen if frozen is not None else head
    err = None if ref is None else math.degrees(wrap(ref - roll_dir))
    aim = None if ref is None else math.degrees(wrap(ref - roll_dir - MORPH_YAW))
    print('t=%5.1f %-9s pos=(%.2f %.2f) yaw %7.1f roll_dir %7.1f path %s err %s aim %s' % (rospy.get_time() - t0, st['state'], px, py,
          math.degrees(yaw), math.degrees(roll_dir), None if ref is None else '%.1f' % math.degrees(ref),
          None if err is None else '%.1f' % err, None if aim is None else '%.1f' % aim), flush=True)
    if st['state'] == 'ROLL' and last != 'ROLL': rospy.sleep(0.)
    last = st['state']
    if c.get_state() in (3, 4, 5, 8, 9): print('final status', c.get_state()); break
