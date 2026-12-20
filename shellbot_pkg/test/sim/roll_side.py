#!/usr/bin/env python3
"""Step 0 (1): skip the tip. Stops trajectory_handler, places the closed robot on its side (contact sector
`contact`), then runs the ROLL steps of trajectory_handler.roll_step_targets (push shell = contact + direction,
closed -> push_goal(PUSH_RADIAL, PUSH_OPENING) in PUSH_TIME, hold ROLL_SETTLE_TIME, back) with the same smooth
time law, `steps` times. Logs the real contact sector, tilt and position after every step.
args: contact direction steps [push_radial_mm push_opening_rad push_time settle_time prop(0|1)]
[prop_opening_rad, default 0.4]
prop 1 (not in trajectory_handler): the planned contact shell is held out as a prop (10 mm, 0.4 rad, as
hold_pose) so the robot stays on its side; between steps the prop moves to the next contact shell in 1 s."""
import sys, math, subprocess, rospy, numpy as np
from std_msgs.msg import Float64MultiArray, Float64
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_matrix, quaternion_about_axis
from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
a = sys.argv[1:]
contact, direction, steps = int(a[0]), int(a[1]), int(a[2])
PR = float(a[3]) if len(a) > 3 else k.PUSH_RADIAL; PO = float(a[4]) if len(a) > 4 else k.PUSH_OPENING
PT = float(a[5]) if len(a) > 5 else k.PUSH_TIME; ST = float(a[6]) if len(a) > 6 else k.ROLL_SETTLE_TIME
PROP = len(a) > 7 and a[7] == '1'
PROPO = float(a[8]) if len(a) > 8 else 0.4
rospy.init_node('roll_side')
up0 = rospy.wait_for_message('/des_upper_positions', Float64MultiArray, timeout=10).data
subprocess.call(['rosnode', 'kill', '/trajectory_handler'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
st = {}
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
pp = rospy.Publisher('des_feet_position', Float64MultiArray, queue_size=1)
pv = rospy.Publisher('des_feet_velocity', Float64MultiArray, queue_size=1)
pc = rospy.Publisher('clik_index', Float64, queue_size=1)
pu = rospy.Publisher('des_upper_positions', Float64MultiArray, queue_size=1)
rospy.sleep(1.)
def closed(j): return np.array([0., 0., k.shell_heading(j), 2 * math.pi])
def propped(j, s):
    g = closed(j); g[0] += s * 10 * math.cos(g[2]); g[1] += s * 10 * math.sin(g[2]); g[3] -= s * PROPO; return g
def sm(tau): return 10*tau**3 - 15*tau**4 + 6*tau**5
def base(prop_j, s=1.):
    P = np.array([closed(j) for j in range(6)])
    if PROP and prop_j is not None: P[prop_j] = propped(prop_j, s)
    return P
def state():
    m = st['o']; q = m.pose.pose.orientation; p = m.pose.pose.position
    R = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]; g = R.T.dot([0, 0, -1.])
    tilt = math.degrees(math.acos(max(-1, min(1, -g[2]))))
    ga = math.atan2(g[1], g[0])
    d = [abs(k.wrap_angle(ga - (k.shell_heading(j) + k.IK_TO_BASE))) for j in range(6)]
    return tilt, int(np.argmin(d)), np.array([p.x, p.y])
def send(P, V):
    pp.publish(Float64MultiArray(data=list(P.flatten()))); pv.publish(Float64MultiArray(data=list(V.flatten())))
    pc.publish(Float64(1)); pu.publish(Float64MultiArray(data=list(up0)))
def hold(secs, prop_j=None):
    t0 = rospy.get_time()
    while rospy.get_time() - t0 < secs:
        s = min(1., (rospy.get_time() - t0) / 2.) if prop_j is not None else 1.
        send(base(prop_j, sm(s)), np.zeros((6, 4))); rospy.sleep(0.05)
hold(3., contact if PROP else None)
h = k.shell_heading(contact) + k.IK_TO_BASE
q = quaternion_about_axis(math.pi / 2, [-math.sin(h), math.cos(h), 0.])
ms = ModelState(); ms.model_name = 'shellbot'; ms.pose.position.z = 0.20
ms.pose.orientation.x, ms.pose.orientation.y, ms.pose.orientation.z, ms.pose.orientation.w = q
rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(ms)
rospy.sleep(0.3)
tilt, c, xy0 = state()
print('PLACED tilt %.1f contact %d (asked %d), push radial %.0f mm opening %.2f rad, push %.1f s settle %.1f s' % (
      tilt, c, contact, PR, PO, PT, ST), flush=True)
planned = contact; moved = 0
for n in range(steps):
    push = (planned + direction) % 6
    goal = closed(push); goal[0] += PR * math.cos(goal[2]); goal[1] += PR * math.sin(goal[2]); goal[3] -= PO
    t0 = rospy.get_time(); tmax = 0.
    while True:
        t = rospy.get_time() - t0
        if t < PT: tau = t / PT; s = 10*tau**3 - 15*tau**4 + 6*tau**5; ds = (30*tau**2 - 60*tau**3 + 30*tau**4) / PT
        elif t < PT + ST: s, ds = 1., 0.
        elif t < 2 * PT + ST:
            tau = (t - PT - ST) / PT; s = 1 - (10*tau**3 - 15*tau**4 + 6*tau**5); ds = -(30*tau**2 - 60*tau**3 + 30*tau**4) / PT
        else: break
        P = base(planned); V = np.zeros((6, 4))
        P[push] += (goal - closed(push)) * s; V[push] = (goal - closed(push)) * ds
        send(P, V); tmax = max(tmax, state()[0]); rospy.sleep(0.02)
    tilt, c, xy = state()
    old = planned; planned = (planned - direction) % 6
    if PROP:                                        # move the prop to the next contact shell
        t0 = rospy.get_time()
        while rospy.get_time() - t0 < 1.:
            s = sm((rospy.get_time() - t0) / 1.); P = base(None)
            P[old] = propped(old, 1 - s); P[planned] = propped(planned, s); send(P, np.zeros((6, 4))); rospy.sleep(0.02)
        tilt, c, xy = state()
    print('step %d push shell %d: tilt %.1f, real contact %d (planned next %d), dist from start %.3f m' % (
          n + 1, push, tilt, c, planned, np.linalg.norm(xy - xy0)), flush=True)
hold(3., planned if PROP else None)
tilt, c, xy = state()
print('RESULT prop %d/%.2f contact0 %d dir %+d steps %d: final tilt %.1f contact %d, dist %.3f m' % (PROP, PROPO, contact, direction, steps, tilt, c, np.linalg.norm(xy - xy0)), flush=True)
