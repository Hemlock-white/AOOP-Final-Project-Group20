import rospy, math, sys
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf.transformations import euler_from_quaternion
st = {}
rospy.init_node('yaw_idle')
rospy.Subscriber('/base_pose_ground_truth', Odometry, lambda m: st.__setitem__('o', m))
rospy.Subscriber('/joint_states', JointState, lambda m: st.__setitem__('j', m))
rospy.sleep(1.)
for i in range(int(sys.argv[1])):
    q = st['o'].pose.pose.orientation; w = st['o'].twist.twist.angular
    j = st['j']; vmax = max(abs(v) for v in j.velocity); emax = max(abs(e) for e in j.effort)
    print('yaw %7.1f  wz %6.2f rad/s  max joint vel %5.2f  max effort %4.2f' % (math.degrees(euler_from_quaternion([q.x, q.y, q.z, q.w])[2]), w.z, vmax, emax), flush=True)
    rospy.sleep(1.)
