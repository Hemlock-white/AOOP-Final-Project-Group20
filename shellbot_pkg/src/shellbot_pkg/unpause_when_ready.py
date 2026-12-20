#!/usr/bin/env python3

# --------- Start the physics only once the leg controller exists ---------
#
# init_gazebo.launch starts Gazebo paused and spawns the robot without -unpause.
# Before, the spawner unpaused at once while the controllers came up ~0.5 s later:
# for that half second every joint was limp, the robot collapsed onto its shells and
# came up turned by about -8 deg (report section 6.6).
#
# The leg controller subscribes to its command topic when it is loaded, before it is
# started. Starting it needs the controller manager's update loop, which only runs while
# the physics runs, so we unpause as soon as that subscriber appears: the controller then
# starts in the first simulation step.

import time
import rospy
import rosgraph
from std_srvs.srv import Empty

COMMAND_TOPIC = '/shellbot_legs_controller/command'
TIMEOUT = 60.0      # [s] wall time; unpause anyway so the simulation never stays frozen

if __name__ == "__main__":

    rospy.init_node('unpause_when_ready', anonymous=False)
    master = rosgraph.Master(rospy.get_name())

    # wall-clock waiting: simulated time does not advance while Gazebo is paused
    start = time.time()
    loaded = False
    while not rospy.is_shutdown() and time.time() - start < TIMEOUT:
        subscribers = dict(master.getSystemState()[1])
        if COMMAND_TOPIC in subscribers:
            loaded = True
            break
        time.sleep(0.1)

    rospy.wait_for_service('/gazebo/unpause_physics')
    rospy.ServiceProxy('/gazebo/unpause_physics', Empty)()

    if loaded:
        rospy.loginfo("leg controller loaded after %.1f s, physics unpaused", time.time() - start)
    else:
        rospy.logwarn("leg controller not loaded after %.0f s, physics unpaused anyway", TIMEOUT)
