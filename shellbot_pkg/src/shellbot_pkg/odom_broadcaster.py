#!/usr/bin/env python3

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


class OdometryBroadcaster:
    def __init__(self):
        self.publisher = rospy.Publisher('/odom', Odometry, queue_size=10)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.subscription = rospy.Subscriber(
            '/base_pose_ground_truth', Odometry, self.publish_measurement, queue_size=1
        )

    def publish_measurement(self, measurement):
        # The simulated odom frame is aligned with Gazebo's world. The p3d
        # plugin reports the twist in base_link and stamps it at measurement time.
        measurement.header.frame_id = 'odom'
        measurement.child_frame_id = 'base_link'
        pose = measurement.pose.pose
        transform = TransformStamped()
        transform.header = measurement.header
        transform.child_frame_id = measurement.child_frame_id
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.broadcaster.sendTransform(transform)
        self.publisher.publish(measurement)


if __name__ == '__main__':
    rospy.init_node('odom_broadcaster')
    OdometryBroadcaster()
    rospy.spin()
