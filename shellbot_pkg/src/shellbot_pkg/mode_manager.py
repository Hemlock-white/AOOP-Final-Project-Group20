#!/usr/bin/env python3
"""Mode manager node: the one place that decides walking vs rolling.

Why it exists
    move_base only knows /cmd_vel. trajectory_handler only knows /cmd_vel
    and /mode. Something must (1) stop the robot before a morph, (2) send
    /mode, (3) wait until the morph is really finished, (4) let velocity
    commands through again. Doing that inside move_base or the gait loop
    would tangle them; this node keeps it in one small state machine.

Graph position
    move_base          --/cmd_vel_nav-------------> mode_manager --/cmd_vel--> trajectory_handler
    move_base          --/move_base/NavfnROS/plan--> mode_manager
    IL policy / you    --/desired_mode------------> mode_manager --/mode-----> trajectory_handler
    imu_monitor        --/shell_state-------------> mode_manager   (settled flag, only with ~use_imu)
    trajectory_handler --/mode_state--------------> mode_manager   (morph really finished?)

    autonomous.launch remaps move_base's cmd_vel to cmd_vel_nav.

States
    WALK -> (target shell)   -> ALIGNING -> STOPPING -> MORPHING -> ROLL
    ROLL -> (target hexapod) -> STOPPING -> MORPHING -> WALK
    ALIGNING: the hexapod turns in place until its rolling direction points
              along the path ahead. The shell gait (Xu et al., ICIA 2018) only
              rolls straight, along base_link yaw kinematic_laws.roll_heading()
              of the moment it closed, so the heading is chosen before closing.
              Closing itself turns the robot by about MORPH_YAW (closing step 1
              drags all six feet round the body), so ALIGNING aims that much
              short of the path; the robot faces the path once it is closed.
    STOPPING: zero velocity for STOP_TIME s and until the robot is still.
    MORPHING: zero velocity until trajectory_handler reports the new mode,
              then until the robot is still or MORPH_GRACE s more (on slippery
              ground the opened hexapod splays and keeps sliding, so it may
              never count as settled); after MORPH_TIMEOUT log an error.
              When leaving ROLL, trajectory_handler first stands the sphere
              up again (phase "right") and only then opens.
    ROLL:     /cmd_vel linear.x = +ROLL_CMD. trajectory_handler only uses its
              sign: tip onto the side once, then roll forward one sector per
              gait step.

"Still" with and without the IMU (~use_imu)
    true : imu_monitor's settled flag (tilt and rolling rate small).
    false: no IMU at all; wait fixed times instead (NO_IMU_SETTLE, and
           MORPH_GRACE after a morph). Used to test what the IMU adds.

Who sets the target
    * /desired_mode ('hexapod' or 'shell') always wins: that is the hook
      for the IL policy of work packages B/C.
    * With ~auto_switch (default true) a distance rule also sets it:
      roll when more than ROLL_MIN_DIST of path is left, walk again when
      less than ROLL_EXIT_DIST is left (walk is slow but precise), or when
      the path ahead turns more than ROLL_MAX_TURN away from the rolling
      heading (the sphere cannot steer).
"""

from math import atan2, hypot, pi

import rospy
import tf2_ros
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseActionResult
from nav_msgs.msg import Path
from std_msgs.msg import Float64MultiArray, String
from tf.transformations import euler_from_quaternion
try:
    import shellbot_kinematic_laws as kinematic_laws
except ImportError:
    from shellbot_pkg import shellbot_kinematic_laws as kinematic_laws

STOP_TIME = 1.0        # [s] zero velocity before asking for a morph
MORPH_TIMEOUT = 120.0  # [s] closing takes ~20 s; leaving ROLL adds "right" before opening
SETTLE_TIMEOUT = 15.0  # [s] stop waiting for "settled" in STOPPING after this
MORPH_GRACE = 2.0      # [s] after /mode_state matches, wait at most this long for "settled"
NO_IMU_SETTLE = 3.0    # [s] without the IMU: time a stop is assumed to need
LOOKAHEAD = 0.5        # [m] path heading = direction to the point this far ahead
ALIGN_TOL = 0.10       # [rad] heading error accepted before closing
ALIGN_GAIN = 1.0       # [1/s] yaw rate = gain * heading error (clipped by the gait)
ALIGN_TIMEOUT = 40.0   # [s] give up aligning and close anyway
MORPH_YAW = 72 * pi / 180  # [rad] yaw change during closing: +72.2 deg mean, sd 1.1, over 5 cycles
                           # (test/sim/morph_yaw.py, Gazebo, p = 300 gains; report section 6.6)
ROLL_CMD = 0.05        # [m/s] forward command in ROLL; only its sign is used
ROLL_MIN_DIST = 2.0    # [m] auto rule: start rolling if more path than this is left
ROLL_EXIT_DIST = 0.8   # [m] auto rule: walk again below this
ROLL_MAX_TURN = 0.5    # [rad] auto rule: walk again if the path ahead turns more than this


def path_points(path_msg):
    return [(p.pose.position.x, p.pose.position.y) for p in path_msg.poses]


def nearest_index(points, x, y):
    return min(range(len(points)), key=lambda i: hypot(points[i][0] - x, points[i][1] - y))


def remaining_length(points, start):
    """Path length from points[start] to the end."""
    return sum(hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
               for i in range(start, len(points) - 1))


def lookahead_point(points, start, distance):
    """First path point at least `distance` along the path from points[start]."""
    travelled = 0.0
    for i in range(start, len(points) - 1):
        travelled += hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
        if travelled >= distance:
            return points[i + 1]
    return points[-1]


def angle_diff(a, b):
    """a - b wrapped to [-pi, pi)."""
    return (a - b + pi) % (2 * pi) - pi


class ModeManager:
    def __init__(self):
        self.auto_switch = rospy.get_param('~auto_switch', True)
        self.use_imu = rospy.get_param('~use_imu', True)
        self.state = 'WALK'
        self.target = 'hexapod'
        self.state_t = rospy.get_time()
        self.nav_cmd = Twist()
        self.settled = False
        self.mode_state = 'hexapod'
        self.mode_state_t = rospy.get_time()   # when mode_state last changed
        self.plan = None                    # list of (x, y) in the map frame
        self.roll_heading = None            # [rad] map-frame heading the sphere rolls along

        self.cmd_pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
        self.mode_pub = rospy.Publisher('mode', String, queue_size=1, latch=True)
        self.state_pub = rospy.Publisher('mode_manager/state', String, queue_size=1, latch=True)
        rospy.Subscriber('cmd_vel_nav', Twist, self.on_nav_cmd)
        rospy.Subscriber('desired_mode', String, self.on_desired_mode)
        if self.use_imu:
            rospy.Subscriber('shell_state', Float64MultiArray, self.on_shell_state)
        rospy.Subscriber('mode_state', String, self.on_mode_state)
        rospy.Subscriber('move_base/NavfnROS/plan', Path, self.on_plan)
        rospy.Subscriber('move_base/result', MoveBaseActionResult, self.on_result)
        self.tf_buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buffer)
        self.state_pub.publish(String(data=self.state))

    # ------------------------------------------------------------ callbacks
    def on_nav_cmd(self, msg):
        self.nav_cmd = msg

    def on_desired_mode(self, msg):
        """msg.data in {'hexapod', 'shell'}."""
        if msg.data in ('hexapod', 'shell'):
            self.target = msg.data

    def on_shell_state(self, msg):
        self.settled = msg.data[4] > 0.5

    def on_mode_state(self, msg):
        if msg.data != self.mode_state:
            self.mode_state_t = rospy.get_time()
        self.mode_state = msg.data

    def on_plan(self, msg):
        self.plan = path_points(msg) if msg.poses else None

    def on_result(self, _msg):
        self.plan = None                    # goal reached, aborted or cancelled

    # ------------------------------------------------------------ helpers
    def robot_pose(self):
        """(x, y, yaw) of base_link in the map frame, or None."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rospy.Time(0))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

    def path_heading(self, pose):
        """Map-frame direction from the robot to the path point LOOKAHEAD ahead, or None."""
        if self.plan is None or pose is None:
            return None
        gx, gy = lookahead_point(self.plan, nearest_index(self.plan, pose[0], pose[1]), LOOKAHEAD)
        if hypot(gx - pose[0], gy - pose[1]) < 1e-3:
            return None
        return atan2(gy - pose[1], gx - pose[0])

    def still(self, elapsed):
        """Is the robot still enough to morph or to move on?"""
        return self.settled if self.use_imu else elapsed > NO_IMU_SETTLE

    def go(self, state):
        rospy.loginfo('mode_manager: %s -> %s', self.state, state)
        self.state, self.state_t = state, rospy.get_time()
        self.state_pub.publish(String(data=state))

    def auto_target(self, pose):
        """Distance and heading rule: roll on long straight stretches, walk near the goal."""
        if self.plan is None or pose is None:
            return 'hexapod' if self.state == 'ROLL' else None
        left = remaining_length(self.plan, nearest_index(self.plan, pose[0], pose[1]))
        if self.state == 'WALK' and left > ROLL_MIN_DIST:
            return 'shell'
        if self.state == 'ROLL':
            if left < ROLL_EXIT_DIST:
                return 'hexapod'
            heading = self.path_heading(pose)
            if heading is not None and self.roll_heading is not None and \
                    abs(angle_diff(heading, self.roll_heading)) > ROLL_MAX_TURN:
                return 'hexapod'
        return None

    # ------------------------------------------------------------ main step
    def update(self):
        """Advance the state machine once (called at 20 Hz)."""
        now = rospy.get_time()
        elapsed = now - self.state_t
        pose = self.robot_pose()
        if self.auto_switch and self.state in ('WALK', 'ROLL'):
            self.target = self.auto_target(pose) or self.target

        cmd = Twist()

        if self.state == 'WALK':
            cmd = self.nav_cmd
            if self.target == 'shell':
                self.go('ALIGNING')

        elif self.state == 'ALIGNING':
            heading = self.path_heading(pose)
            offset = kinematic_laws.roll_heading()          # rolling direction in base_link
            # yaw needed now so that, after closing turns the body by MORPH_YAW,
            # yaw + offset points along the path
            error = 0.0 if heading is None else angle_diff(heading - offset - MORPH_YAW, pose[2])
            if abs(error) < ALIGN_TOL or elapsed > ALIGN_TIMEOUT or self.target != 'shell':
                if elapsed > ALIGN_TIMEOUT:
                    rospy.logwarn('mode_manager: closing with heading error %.2f rad', error)
                self.roll_heading = None if pose is None else pose[2] + error + offset + MORPH_YAW
                self.go('STOPPING' if self.target == 'shell' else 'WALK')
            else:
                cmd.angular.z = ALIGN_GAIN * error

        elif self.state == 'ROLL':
            cmd.linear.x = ROLL_CMD
            if self.target == 'hexapod':
                self.go('STOPPING')

        elif self.state == 'STOPPING':
            if elapsed > STOP_TIME and (self.still(elapsed) or elapsed > SETTLE_TIMEOUT):
                if not self.still(elapsed):
                    rospy.logwarn('mode_manager: morphing although the robot is not settled')
                self.mode_pub.publish(String(data=self.target))
                self.go('MORPHING')

        elif self.state == 'MORPHING':
            since = now - self.mode_state_t
            done = self.mode_state == self.target and \
                ((self.use_imu and self.settled) or since > MORPH_GRACE)
            if done:
                self.go('ROLL' if self.target == 'shell' else 'WALK')
            elif elapsed > MORPH_TIMEOUT:
                rospy.logerr('mode_manager: morph to %s timed out (mode_state = %s)',
                             self.target, self.mode_state)
                self.target = 'shell' if self.mode_state == 'shell' else 'hexapod'
                self.go('ROLL' if self.target == 'shell' else 'WALK')

        self.cmd_pub.publish(cmd)


if __name__ == '__main__':
    rospy.init_node('mode_manager')
    node = ModeManager()
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        node.update()
        rate.sleep()
