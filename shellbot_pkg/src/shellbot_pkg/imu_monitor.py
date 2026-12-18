#!/usr/bin/env python3
"""IMU monitor node: turns raw /imu into the few numbers the robot needs.

Graph position
    Gazebo IMU plugin (models/sensors.urdf.xacro) --/imu--> imu_monitor
    imu_monitor --/shell_state--> trajectory_handler (rolling feedback)
                               --> mode_manager     (morph finished? tilt ok?)

Publishes /shell_state (std_msgs/Float64MultiArray), 5 values:
    [0] roll_angle  [rad]   accumulated rotation about the rolling axis
    [1] roll_rate   [rad/s] angular speed about that axis
    [2] tilt        [rad]   angle between body z and world z
    [3] shake       [rad/s] std of angular velocity over the last WINDOW s
    [4] settled     0 / 1   tilt < SETTLE_TILT and |rate| < SETTLE_RATE
                            for SETTLE_TIME s (used as "morph done")
"""

import rospy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

RATE_HZ = 50
WINDOW = 1.0          # [s]   window for the shake statistic
SETTLE_TILT = 0.05    # [rad]
SETTLE_RATE = 0.05    # [rad/s]
SETTLE_TIME = 0.5     # [s]


class ImuMonitor:
    def __init__(self):
        self.pub = rospy.Publisher('shell_state', Float64MultiArray, queue_size=1)
        rospy.Subscriber('imu', Imu, self.on_imu, queue_size=50)
        # TODO: state for integration and the shake window

    def on_imu(self, msg):
        """Store the newest orientation / angular velocity."""
        # TODO
        pass

    def compute(self):
        """Return the 5 values listed in the module docstring."""
        # TODO: tilt from quaternion, roll_rate from angular_velocity,
        #       roll_angle by integrating roll_rate * dt
        raise NotImplementedError

    def spin(self):
        rate = rospy.Rate(RATE_HZ)
        while not rospy.is_shutdown():
            # TODO: self.pub.publish(Float64MultiArray(data=self.compute()))
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('imu_monitor')
    ImuMonitor().spin()
