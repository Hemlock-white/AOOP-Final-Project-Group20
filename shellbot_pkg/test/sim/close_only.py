#!/usr/bin/env python3
"""Setup only: sends /mode shell and waits until mode_state reports shell (robot closed), then 4 s."""
import rospy
from std_msgs.msg import String
st = {'m': None}
rospy.init_node('close_only')
rospy.Subscriber('/mode_state', String, lambda m: st.__setitem__('m', m.data))
p = rospy.Publisher('/mode', String, queue_size=1, latch=True); rospy.sleep(1); p.publish(String('shell'))
t0 = rospy.get_time()
while st['m'] != 'shell' and rospy.get_time() - t0 < 150: rospy.sleep(0.5)
rospy.sleep(4); print('closed', st['m'], round(rospy.get_time() - t0, 1))
