#!/usr/bin/env python3

import rospy
import tf2_ros
import tf_conversions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from geometry_msgs.msg import Twist
import math

class OdometryBroadcaster:
    def __init__(self):
        rospy.init_node('odom_broadcaster')

        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel_callback)

        # Initial robot state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_time = rospy.Time.now()

        self.linear_vel = 0.0
        self.angular_vel = 0.0

        self.rate = rospy.Rate(10)
        self.loop()

    def cmd_vel_callback(self, msg):
        self.linear_vel = msg.linear.x
        self.angular_vel = msg.angular.z

    def loop(self):
        while not rospy.is_shutdown():
            current_time = rospy.Time.now()
            dt = (current_time - self.last_time).to_sec()

            # Simple dead reckoning odometry integration
            delta_x = self.linear_vel * math.cos(self.yaw) * dt
            delta_y = self.linear_vel * math.sin(self.yaw) * dt
            delta_yaw = self.angular_vel * dt

            self.x += delta_x
            self.y += delta_y
            self.yaw += delta_yaw

            # Prepare quaternion from yaw
            q = tf_conversions.transformations.quaternion_from_euler(0, 0, self.yaw)
            odom_quat = Quaternion(*q)

            # Broadcast tf: odom -> base_link
            t = TransformStamped()
            t.header.stamp = current_time
            t.header.frame_id = "odom"
            t.child_frame_id = "base_link"
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation = odom_quat
            self.tf_broadcaster.sendTransform(t)

            # Publish Odometry msg
            odom = Odometry()
            odom.header.stamp = current_time
            odom.header.frame_id = "odom"

            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation = odom_quat

            odom.child_frame_id = "base_link"
            odom.twist.twist.linear.x = self.linear_vel
            odom.twist.twist.angular.z = self.angular_vel

            self.odom_pub.publish(odom)

            self.last_time = current_time
            self.rate.sleep()

if __name__ == '__main__':
    try:
        OdometryBroadcaster()
    except rospy.ROSInterruptException:
        pass
