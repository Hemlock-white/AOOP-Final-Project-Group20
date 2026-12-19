#!/usr/bin/env python3
"""IMU monitor node: turns raw /imu into the few numbers the robot needs.

Graph position
    Gazebo IMU plugin (models/sensors.urdf.xacro) --/imu--> imu_monitor
    imu_monitor --/shell_state--> mode_manager   (morph finished? robot still?)
                                                 (only with use_imu:=true)

Publishes /shell_state (std_msgs/Float64MultiArray), 5 values:
    [0] roll_angle  [rad]   total rotation about horizontal axes since start
    [1] roll_rate   [rad/s] size of the horizontal part of the angular velocity
                            (world frame), averaged over RATE_WINDOW. Rolling
                            turns the sphere about a horizontal axis; spinning in
                            place (yaw) does not count.
    [2] tilt        [rad]   angle between body z and world z
    [3] shake       [rad/s] std of |angular velocity| over the last WINDOW s
    [4] settled     0 / 1   tilt < SETTLE_TILT and roll_rate < SETTLE_RATE
                            for SETTLE_TIME s in a row

Why horizontal and averaged
    * The closed sphere slowly spins about its vertical axis in Gazebo
      (about 0.5 rad/s). That spin is harmless, so we drop the z part.
    * The body also jitters: the stiff joint PIDs (p = 10000) make the
      angular velocity swing +-0.4 rad/s many times a second while the tilt
      stays below 0.02 rad. Averaging the *vector* over RATE_WINDOW cancels
      the back-and-forth jitter; a real roll keeps one direction and stays.

The maths (no tf needed)
    q = IMU orientation (body -> world).  R = rotation matrix of q.
    body z in world = third column of R  -> tilt = acos(R[2][2])
    omega_world = R @ omega_body         -> roll_rate = |omega_world[x, y]|

Rolling on the side (shell gait, see trajectory_handler)
    The rolling sphere lies on its side, so its tilt is about pi/2 and
    `settled` (which needs a small tilt) stays 0 while it lies there. That is
    fine for mode_manager, which only asks for `settled` when the robot
    stands (before a morph, and after "right" + opening). For the IMU version
    of the gait, contact_leg_from_gravity() tells which leg touches the ground.
"""

from collections import deque
from math import acos, sqrt

import numpy as np
import rospy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

RATE_HZ = 50
WINDOW = 1.0          # [s]   window for the shake statistic
SETTLE_TILT = 0.10    # [rad] about 6 deg: closed sphere and standing hexapod both pass
SETTLE_RATE = 0.25    # [rad/s] above the jitter left after averaging (~0.15)
SETTLE_TIME = 0.5     # [s]
RATE_WINDOW = 1.0     # [s]   averaging window for roll_rate (removes jitter)


def quat_to_matrix(x, y, z, w):
    """3x3 rotation matrix of a unit quaternion (body -> world)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def tilt_and_horizontal_omega(quat, omega_body):
    """Return (tilt, [wx, wy]) : tilt angle and the horizontal world angular velocity."""
    R = quat_to_matrix(*quat)
    tilt = acos(max(-1.0, min(1.0, R[2, 2])))
    omega_world = R @ np.asarray(omega_body, dtype=float)
    return tilt, omega_world[:2]


def contact_leg_from_gravity(quat):
    """0-based leg whose sector touches the ground, for the IMU version of the gait.

    Gravity in the body frame is R^T @ [0, 0, -1]. On the side its direction
    in the body x-y plane points at the lowest sector; the leg whose closed
    shell heading (kinematic_laws.shell_heading(leg) + IK_TO_BASE in base_link)
    is nearest to it is the contact leg. Returns None while the robot stands
    upright (tilt below pi/4). Not used yet: the open-loop gait in
    trajectory_handler counts the contact leg; this replaces the count once
    the open-loop version has been tested (with / without IMU comparison).
    """
    raise NotImplementedError("shell rolling gait, IMU version: after the open-loop tests")


class ImuMonitor:
    def __init__(self):
        self.pub = rospy.Publisher('shell_state', Float64MultiArray, queue_size=1)
        rospy.Subscriber('imu', Imu, self.on_imu, queue_size=50)
        self.msg = None              # newest Imu message
        self.last_t = None           # time of the previous compute()
        self.roll_angle = 0.0
        self.calm_since = None       # time when the robot became calm
        self.speeds = deque()        # (t, |omega|) for the shake window
        self.horizontal = deque()    # (t, [wx, wy]) for the roll_rate average

    def on_imu(self, msg):
        """Store the newest orientation / angular velocity."""
        self.msg = msg

    def compute(self, now):
        """Return the 5 values listed in the module docstring."""
        q = self.msg.orientation
        w = self.msg.angular_velocity
        tilt, w_xy = tilt_and_horizontal_omega((q.x, q.y, q.z, q.w), (w.x, w.y, w.z))
        self.horizontal.append((now, w_xy))
        while self.horizontal[0][0] < now - RATE_WINDOW:
            self.horizontal.popleft()
        mean_xy = np.mean([v for _, v in self.horizontal], axis=0)
        roll_rate = float(sqrt(mean_xy[0] ** 2 + mean_xy[1] ** 2))

        dt = 0.0 if self.last_t is None else now - self.last_t
        self.last_t = now
        self.roll_angle += roll_rate * dt

        self.speeds.append((now, sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2)))
        while self.speeds and self.speeds[0][0] < now - WINDOW:
            self.speeds.popleft()
        shake = float(np.std([s for _, s in self.speeds]))

        calm = tilt < SETTLE_TILT and roll_rate < SETTLE_RATE
        if not calm:
            self.calm_since = None
        elif self.calm_since is None:
            self.calm_since = now
        settled = calm and now - self.calm_since >= SETTLE_TIME

        return [self.roll_angle, roll_rate, tilt, shake, float(settled)]

    def spin(self):
        rate = rospy.Rate(RATE_HZ)
        while not rospy.is_shutdown():
            if self.msg is not None:
                values = self.compute(rospy.get_time())
                self.pub.publish(Float64MultiArray(data=values))
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('imu_monitor')
    ImuMonitor().spin()
