#!/usr/bin/env python3
"""Measure how much closing (and opening) turns the robot, for mode_manager.MORPH_YAW.
Run with gait_test.launch. For each cycle: /mode shell, wait for /mode_state shell and a still
robot, /mode hexapod, wait again. Yaw from Gazebo ground truth.
args: cycles"""
import sys, math, rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion

st = {'mode': None, 'o': None}
rospy.init_node('morph_yaw')
rospy.Subscriber('/mode_state', String, lambda m: st.__setitem__('mode', m.data))
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
pub = rospy.Publisher('/mode', String, queue_size=1, latch=True)

def yaw():
    q = st['o'].pose.pose.orientation
    return math.degrees(euler_from_quaternion([q.x, q.y, q.z, q.w])[2])

def wrap(a): return (a + 180.) % 360. - 180.

def settle(timeout=10.):
    """wait until the body yaw rate stays below 1 deg/s for 1 s"""
    t0 = rospy.get_time(); calm = 0.
    while rospy.get_time() - t0 < timeout and calm < 1.:
        rospy.sleep(0.1)
        calm = calm + 0.1 if abs(st['o'].twist.twist.angular.z) < math.radians(1.) else 0.

def morph(target):
    y0 = yaw(); t0 = rospy.get_time()
    pub.publish(String(target))
    while st['mode'] != target and rospy.get_time() - t0 < 150: rospy.sleep(0.2)
    if st['mode'] != target: print('  %s did not finish' % target, flush=True); return None
    settle()
    return wrap(yaw() - y0), rospy.get_time() - t0

rospy.sleep(2.); settle()
closes, opens = [], []
for i in range(int(sys.argv[1])):
    c = morph('shell')
    o = morph('hexapod')
    if c is None or o is None: break
    closes.append(c[0]); opens.append(o[0])
    print('cycle %d: closing %+6.1f deg (%.0f s), opening %+6.1f deg (%.0f s)' % (i + 1, c[0], c[1], o[0], o[1]), flush=True)
if closes:
    mean = sum(closes) / len(closes)
    sd = (sum((x - mean) ** 2 for x in closes) / len(closes)) ** 0.5
    print('RESULT closing yaw mean %+.1f deg, sd %.1f, range %+.1f..%+.1f (n=%d); opening mean %+.1f deg'
          % (mean, sd, min(closes), max(closes), len(closes), sum(opens) / len(opens)), flush=True)
