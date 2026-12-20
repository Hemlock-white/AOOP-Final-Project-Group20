#!/usr/bin/env python3
"""RL navigation node (work package D): the PPO policy trained on the 2D surrogate drives the hexapod.

  /scan (LaserScan) + /odom (ground truth, odom_broadcaster) + goal  ->  policy  ->  /cmd_vel

The policy never sees the map: 36 LiDAR sectors, the goal in the robot frame and its previous action
(rl/shellbot_rl/obs.py, the same code as in training). It runs at 2 Hz like the surrogate (0.5 s steps).

Params
  ~rl_path   directory that contains the shellbot_rl package (pure numpy part is enough)
  ~policy    exported actor .npz (rl/shellbot_rl/export.py), or 'go_to_goal' / 'potential_field'
  ~rate      control rate [Hz] (2.0)
  ~goal_tol  [m] (0.25)
Topics
  sub  rl_nav/goal (geometry_msgs/PoseStamped, odom/world frame)   pub rl_nav/status (String: idle|active|reached)
"""
import math
import sys

import numpy as np
import rospy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RLNav(object):
    def __init__(self):
        sys.path.insert(0, rospy.get_param('~rl_path', '/opt/rl'))
        from shellbot_rl import obs as O
        from shellbot_rl import policies as P
        self.O = O
        spec = rospy.get_param('~policy', 'go_to_goal')
        if spec == 'go_to_goal':
            self.policy = P.GoToGoalPolicy()
        elif spec == 'potential_field':
            self.policy = P.PotentialFieldPolicy()
        else:
            self.policy = P.NumpyMLPPolicy(spec)
        self.goal_tol = rospy.get_param('~goal_tol', 0.25)
        self.rate = rospy.get_param('~rate', 2.0)
        self.scan = None
        self.angles = None
        self.pose = None
        self.goal = None
        self.prev_action = np.zeros(O.ACT_DIM)
        self.cmd_pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
        self.status_pub = rospy.Publisher('rl_nav/status', String, queue_size=1, latch=True)
        rospy.Subscriber('scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber('odom', Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber('rl_nav/goal', PoseStamped, self.on_goal, queue_size=1)
        rospy.Subscriber('rl_nav/cancel', String, self.on_cancel, queue_size=1)
        self.status_pub.publish(String(data='idle'))
        rospy.loginfo('rl_nav: policy %s', spec)

    def on_scan(self, msg):
        self.scan = np.array(msg.ranges, dtype=np.float64)
        if self.angles is None or len(self.angles) != len(self.scan):
            self.angles = msg.angle_min + msg.angle_increment * np.arange(len(self.scan))

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.prev_action = np.zeros(self.O.ACT_DIM)
        self.policy.reset()
        self.status_pub.publish(String(data='active'))
        rospy.loginfo('rl_nav: goal %.2f %.2f', *self.goal)

    def on_cancel(self, _msg):
        self.goal = None
        self.cmd_pub.publish(Twist())
        self.status_pub.publish(String(data='idle'))

    def spin(self):
        r = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            if self.goal is not None and self.scan is not None and self.pose is not None:
                x, y, yaw = self.pose
                if math.hypot(self.goal[0] - x, self.goal[1] - y) < self.goal_tol:
                    self.goal = None
                    self.cmd_pub.publish(Twist())
                    self.status_pub.publish(String(data='reached'))
                else:
                    gb = self.O.goal_in_body(x, y, yaw, self.goal[0], self.goal[1])
                    o = self.O.build_obs(self.scan, gb, self.prev_action, angles=self.angles)
                    a = np.asarray(self.policy.act(o), dtype=np.float64)
                    self.prev_action = np.clip(a, -1, 1)
                    vx, vy, wz = self.O.action_to_cmd(a)
                    t = Twist()
                    t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
                    self.cmd_pub.publish(t)
            r.sleep()


if __name__ == '__main__':
    rospy.init_node('rl_nav')
    RLNav().spin()
