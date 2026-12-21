#!/usr/bin/env python3

# --------- Trajectories generation node ---------

import rospy
from math import pi, sin, cos, sqrt, tan
import numpy as np
import time
try:
    import shellbot_kinematic_laws as kinematic_laws
except ImportError:
    from shellbot_pkg import shellbot_kinematic_laws as kinematic_laws
try:
    import gait_styles
except ImportError:
    from shellbot_pkg import gait_styles
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String, Float64
from shellbot_pkg.msg import Pose

#add gazebo pose usage
from gazebo_msgs.msg import ModelStates
from tf.transformations import euler_from_quaternion
#add end

# ---------------------------------------------- global variables ----------------------------------------------
# Discrete time sampling interval for gait desired positions
DT = .05  # [s]

# ------------- gait values ------------
GAIT_STEP_TIME = kinematic_laws.GAIT_STEP_TIME
FW_MAX_DIST = LAT_MAX_DIST = kinematic_laws.STRIDE_HALF_MM
MAX_ROT = kinematic_laws.TURN_HALF_RAD
Z_STEP_RAISE = 30.  # [mm] Z lift for non-resting foot

is_moving = False
gait_state = 0.             # rest: 0 | step right: 1 | step left: -1
upper_legs_state = 0.       # up: 0 | down: 1
tau = 0.                    # normalized step time [0,1]; module-level so on_move_update callback can read it

# gait styles (Strategy, gait_styles.py): /gait_style selects one, applied only at a gait-cycle boundary
style_selector = gait_styles.GaitStyleSelector()
NORMAL_STYLE = gait_styles.STYLES['normal']
last_cmd = (0., 0., 0.)     # last /cmd_vel (vx, vy, wz); fractions are recomputed when the style changes
body_dz = 0.                # [mm] body raise applied to the rest pose; ramps to the active style's value
BODY_DZ_RATE = 20.          # [mm/s] ramp of the body height while standing

# upper coordinates initialization
up_quote = 1.
up_angle = 0.

# pose angles initializtion
phi = 0.
theta = 0.
psi = 0.

# current velocities as percentual of the maximum --> sono i valori che compaiono nella schermata di teleop_key.py
forward_speed_perc = 0.   # [-1, .. , 1]
lateral_speed_perc = 0.   # [-1, .. , 1]
rotation_speed_perc = 0.  # [-1, .. , 1]
up_pos_speed_perc = 0.    # [-1, .. , 1]
up_rot_speed_perc = 0.    # [-1, .. , 1]

# des_feet-related matrices initialization
des_feet_position = np.array([[0. for j in range(4)] for i in range(6)])
des_feet_velocity = np.array([[0. for j in range(4)] for i in range(6)])

# message to be sent in /des_feet_position topic
des_feet_msg = Float64MultiArray()
des_feet_msg.layout.dim = [MultiArrayDimension()]
des_feet_msg.layout.dim[0].stride = 1
des_feet_msg.layout.dim[0].size = 24

# message to be sent in /des_feet_velocity topic
des_feet_vel_msg = Float64MultiArray()
des_feet_vel_msg.layout.dim = [MultiArrayDimension()]
des_feet_vel_msg.layout.dim[0].stride = 1
des_feet_vel_msg.layout.dim[0].size = 24

# message to be sent in /theta1 topic
theta1_msg = Float64()

# message to be sent in /clik_index topic
clik_index_msg = Float64()

# message to be sent in /upper_positions topic
des_upper_positions_msg = Float64MultiArray()
des_upper_positions_msg.layout.dim = [MultiArrayDimension()]
des_upper_positions_msg.layout.dim[0].stride = 1
des_upper_positions_msg.layout.dim[0].size = 2

# robot body parameters, taken from shellbot_kinematic_laws
starting_z = kinematic_laws.STARTING_Z
l_o0_z = kinematic_laws.l_o0_z
l_o0_x = kinematic_laws.l_o0_x
# l_01_z = 0 --> h1 = 0
l_01_x = kinematic_laws.l_01_x
l_12_x = kinematic_laws.l_12_x
l_12_z = kinematic_laws.l_12_z
l_23_x = kinematic_laws.l_23_x
l_23_z = kinematic_laws.l_23_z
l_34_x = kinematic_laws.l_34_x
# l_34_x = 0 --> h4 = 0
delta = kinematic_laws.delta
epsilon = kinematic_laws.epsilon
xsup = kinematic_laws.xsup
ysup = kinematic_laws.ysup
h1 = kinematic_laws.h1_sup
r2 = kinematic_laws.r2
ls1 = kinematic_laws.ls1
d1 = kinematic_laws.d1
theta_1_open = kinematic_laws.theta_1_open
theta_1_close = kinematic_laws.theta_1_close
theta_2_still = kinematic_laws.theta_2_still
theta_3_still = kinematic_laws.theta_3_still
theta_4_still = kinematic_laws.theta_4_still
radius = kinematic_laws.radius

current_yaw = 0.
desired_yaw = 0.
actual_feet = None

# trajectory constants
height = -162.3      # robot center - ground distance (in robot frame)
dist = 270

current_position = np.array([])    # current positions vector initialization
actual_centers = None              # 6 x [x, y, phi, theta] of the sphere centres, filled by /actual_centers

# modes: hexapod, shell, to_hexapod, to_shell
mode = "hexapod"     # mode initialization
shell_phase = "hold" # inside mode "shell": hold | tip | side | roll | right   (see the rolling gait section)
roll_direction = 0   # inside mode "shell": +1 / -1 = roll forward / back (kinematic_laws.roll_heading), 0 = stop
shell_open_request = False   # /mode "hexapod" arrived while lying on the side: stand up first

# boolean value for commands enabling
# enable_commands = True

def gait_endpoint(leg, support, forward, lateral, turn, style=NORMAL_STYLE):
    # A stance foot moves opposite to the commanded body translation and yaw.
    # style: gait_styles.GaitStyle (normal = FW_MAX_DIST, MAX_ROT, height of the original gait)
    sign = -1 if support else 1
    angle = (leg - 1) * pi / 3 + sign * style.turn_half_rad * turn
    x = dist * cos(angle) - l_23_z * sin(angle) + sign * style.stride_half_mm * forward
    y = dist * sin(angle) + l_23_z * cos(angle) + sign * style.stride_half_mm * lateral
    return np.array([x, y, height - style.body_dz_mm + x * tan(theta) + y * tan(psi)])


def gait_sample(start, end, swing, phase, style=NORMAL_STYLE):
    # style: step time and foot lift (normal = GAIT_STEP_TIME, Z_STEP_RAISE)
    step_time, z_raise = style.step_time, style.z_raise_mm
    if swing and style.swing_profile == 'box':
        return box_swing_sample(start, end, phase, style)
    delta = end - start
    position = start + smooth(phase) * delta
    velocity = smooth_rate(phase) * delta / step_time
    if swing:
        position[2] += z_raise * sin(pi * phase)**2
        velocity[2] += z_raise * pi * sin(2 * pi * phase) / step_time
    return position, velocity


def box_swing_sample(start, end, phase, style):
    # swing foot: rise straight up during the first `lift_share` of the step, move across at full height,
    # come straight down during the last `lift_share` (clears block edges a sine arc would clip)
    a, step_time = style.lift_share, style.step_time
    delta = end - start
    position, velocity = start.copy(), np.zeros(3)
    if phase <= a:                                   # lift
        position[2] += style.z_raise_mm * smooth(phase / a)
        velocity[2] = style.z_raise_mm * smooth_rate(phase / a) / (a * step_time)
    elif phase < 1 - a:                              # across, at full height
        u = (phase - a) / (1 - 2 * a)
        position = start + smooth(u) * delta
        position[2] = start[2] + smooth(u) * delta[2] + style.z_raise_mm
        velocity = smooth_rate(u) * delta / ((1 - 2 * a) * step_time)
    else:                                            # down onto the end point
        position = end.copy()
        position[2] += style.z_raise_mm * smooth((1 - phase) / a)
        velocity[2] = -style.z_raise_mm * smooth_rate((1 - phase) / a) / (a * step_time)
    return position, velocity


# upper legs trajectories
def upper_trajectories(up_quote, up_angle):

    z_desidered = z_down + (z_up - z_down) * up_quote
    theta_desidered = theta_close + theta_open * up_angle

    z_next = z_desidered + radius/2 * tan(theta_desidered - pi/2)
    theta_next = theta_desidered

    return z_next, theta_next


# bottom legs trajectories for making robot close
def bottom_closure_positions(leg_j, is_first_step, tau, q1, q1_old, q1_radial):

    if is_first_step:
        resting_legs = [0, 2, 4]
        moving_legs = [1, 3, 5]
    else:
        resting_legs = [1, 3, 5]
        moving_legs = [0, 2, 4]

    l_01_x = 100.        # value temporary changed for better equations behaviour

    # these feet will be kept to the ground "pushing backward"
    if leg_j in resting_legs and is_first_step:

        posx = (dist - l_01_x * (1-cos(q1_old))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1_old))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height

    # these feet will advance
    elif leg_j in moving_legs and is_first_step:

        posx = (dist - l_01_x * (1-cos(q1))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height + Z_STEP_RAISE * sin((tau)*pi)

    # these feet will be kept to the ground "pushing backward"
    elif leg_j in resting_legs and not is_first_step:

        posx = (dist - l_01_x * (1-cos(q1))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height

    # these feet will advance
    elif leg_j in moving_legs and not is_first_step:

        posx = (dist - l_01_x * (1-cos(q1))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height + Z_STEP_RAISE * sin((tau)*pi)

    else:

        raise Exception('left_step: leg_j must be in [1-6]')

    final_position = np.array([posx, posy, posz])                       # filled by this function
    start_position = np.array(actual_feet[3*leg_j : 3*leg_j + 3])       # filled by actual_feet callback

    if leg_j in moving_legs:

        # convex combination of initial and final state (position), plus a lift on Z.
        current_position = start_position[0:2] * (1-tau) + final_position[0:2] * tau
        current_position = np.append(current_position, posz)

    else:

        current_position = np.array([posx, posy, posz])

    l_01_x = 120.

    return current_position


# pose [x, y, phi, theta] of a sphere centre when the robot is a closed ball (leg_j is 0-based)
def closed_center(leg_j):

    return np.array([0., 0., -72*pi/180 + leg_j*pi/3, 2*pi])


# pose where opening step 1 leaves a sphere centre (0-based leg index)
def open_center(leg_j):

    a = (leg_j + 1) * pi/3
    return np.array([-26.6*cos(a) + 29.9*sin(a), -29.9*cos(a) - 26.6*sin(a), -2.29 + a, 2*pi - 0.38])


# time law: s goes 0 -> 1 like tau, but starts and stops with zero speed
def smooth(tau):

    return (1 - cos(pi*tau)) / 2


# ds/dtau, the slope of smooth()
def smooth_rate(tau):

    return pi/2 * sin(pi*tau)


SHELL_TILT = 0.5    # [rad] extra theta at mid-step: tips the moving shell up so it clears its neighbours

# moving shell: straight line start -> goal, plus a bulge that rises and falls once
def shell_center_pose(start, goal, s):

    lift = sin(pi*s)                         # 0 -> 1 -> 0 while s goes 0 -> 1
    bulge = radius * (1 - cos(lift))         # [mm] outward push along the goal heading
    pose = start + (goal - start) * s        # all four coordinates are interpolated
    pose[0] += bulge * cos(goal[2])
    pose[1] += bulge * sin(goal[2])
    pose[3] += SHELL_TILT * lift
    return pose


# time derivative of shell_center_pose: d/dt = d/ds * ds/dt (chain rule)
def shell_center_velocity(start, goal, s, ds_dt):

    lift = sin(pi*s)
    dlift = pi * cos(pi*s)                   # d(lift)/ds
    dbulge = radius * sin(lift) * dlift      # d(bulge)/ds
    vel = goal - start                       # d/ds of the straight line
    vel[0] += dbulge * cos(goal[2])
    vel[1] += dbulge * sin(goal[2])
    vel[3] += SHELL_TILT * dlift
    return vel * ds_dt


# ------------- shell rolling gait -------------
#
# Sources
#   [1] W. Xu, S. Wang, J. Fu, P. Kang, "A Morphing Mobile Robot with
#       Six-legged and Spherical Movement Modes", ICIA 2018, section IV.A.3,
#       Fig. 10-12, eq. 13-22.
#   [2] Zuccaro, Mazzolini, Martelli, "Progetto esapode sferico": kinematics,
#       closure conditions and the shell-centre CLIK (clik_index = 1), already
#       used by the closing / opening code above. No rolling.
#   [V] K. Halvorsen, MorpHex video https://youtu.be/HuC6q9kbryw, 00:50-01:30
#       and 01:50-02:20: how the closed robot tips onto its side, rolls with
#       its shells, and stands up again.
#
# How it rolls ([1], [V] 01:05-01:20)
#   The sphere lies on its side, polar axis (body z) horizontal, and rolls in
#   its equatorial plane like a wheel; one shell sector touches the ground.
#   The shell just behind the contact pushes out along its own heading until
#   its rim reaches past the contact point. The support moves behind the mass
#   centre and gravity tips the sphere forward (Fig. 11, eq. 22 of [1]); the
#   shell comes back and the next sector is in contact (Fig. 12: leg 1 -> 6 -> 5).
#
# What [1] does not describe ("not in [1]")
#   tip   ([V] 01:51-01:56) one lower shell opens like a petal; its tip goes
#         below the flat face the closed robot stands on and lifts that side
#         until the robot falls onto the opposite side.
#   right ([V] ~02:12-02:16) the upper shells open together; the sphere rolls
#         back onto its flat bottom, the shells close, then "to_hexapod".
#
# Sizes come from the offline kinematic check test/check_shell_reach.py:
#   tip  : opening 0.4 rad + 10 mm out puts the kick tip 39 mm below the flat
#          face: ~18 deg of tilt, 9.6 deg are needed.
#   roll : the push shell reaches the ground only beyond ~45 mm; 60 mm lifts
#          the sphere ~8 mm onto its rim, behind the mass centre (+4.8 N m).
#   The first attempt (60 mm out with theta +0.8 rad) has no IK solution.
#
# Phases inside mode "shell" (global shell_phase)
#   hold   upright, all shells closed                                   (as before)
#   tip    roll_direction != 0 while upright -> kick onto the side      (not in [1])
#   side   lying on the side, shells closed, waiting for a command
#   roll   one roll step: push, wait for the tip-over, shell back
#   right  /mode "hexapod" while on the side -> stand up, then "to_hexapod" (not in [1])
#
# Open loop vs IMU
#   This version is open loop: the contact leg starts as the leg opposite the
#   kick shell and is counted one sector per step. The IMU version will read
#   it from gravity in the body frame (imu_monitor.contact_leg_from_gravity).
#
# Directions: roll_direction +1 rolls towards base_link yaw
#   kinematic_laws.roll_heading() (+18 deg); the contact leg index then
#   decreases by one per step, as in Fig. 12 of [1].

# sizes and times live in shellbot_kinematic_laws, next to the walking gait's
TIP_RADIAL, TIP_OPENING = kinematic_laws.TIP_RADIAL, kinematic_laws.TIP_OPENING
TIP_PUSH_TIME, TIP_HOLD_TIME = kinematic_laws.TIP_PUSH_TIME, kinematic_laws.TIP_HOLD_TIME
PUSH_RADIAL, PUSH_OPENING = kinematic_laws.PUSH_RADIAL, kinematic_laws.PUSH_OPENING
PUSH_TIME, ROLL_SETTLE_TIME = kinematic_laws.PUSH_TIME, kinematic_laws.ROLL_SETTLE_TIME
RIGHT_OPEN_TIME, RIGHT_HOLD_TIME = kinematic_laws.RIGHT_OPEN_TIME, kinematic_laws.RIGHT_HOLD_TIME


def push_goal(leg_j, radial, opening):
    """Shell-centre pose of a pushing shell: closed_center moved `radial` mm out, theta opened."""
    goal = closed_center(leg_j)
    goal[0] += radial * cos(goal[2])
    goal[1] += radial * sin(goal[2])
    goal[3] -= opening
    return goal


def kick_profile(t, move_time, hold_time):
    """s and ds/dt of a closed -> goal -> hold -> closed move; done once t >= 2 move + hold."""
    if t < move_time:
        tau = t / move_time
        return smooth(tau), smooth_rate(tau) / move_time, False
    if t < move_time + hold_time:
        return 1., 0., False
    tau = min((t - move_time - hold_time) / move_time, 1.)
    return 1. - smooth(tau), -smooth_rate(tau) / move_time, tau >= 1.


def one_shell_moves(leg_j, goal, s, ds_dt):
    """6 x 4 targets and velocities: every shell closed, shell leg_j a fraction s of the way to goal."""
    targets = np.array([closed_center(j) for j in range(6)])
    velocities = np.zeros((6, 4))
    targets[leg_j] = targets[leg_j] + (goal - targets[leg_j]) * s
    velocities[leg_j] = (goal - closed_center(leg_j)) * ds_dt
    return targets, velocities


def next_contact_leg(leg_j, direction):
    """Leg (0-based) in contact after one step: forward (+1) decreases the index, as in Fig. 12 of [1]."""
    return (leg_j - direction) % 6


def roll_step_targets(contact_leg, direction, t):
    """Shell centres and velocities at time t inside one roll step, and done.

    The push shell is the one behind the motion, contact_leg + direction. It
    moves closed -> push_goal (PUSH_TIME), holds while gravity tips the sphere
    (ROLL_SETTLE_TIME) and comes back (PUSH_TIME), with the smooth() time law
    so position and velocity are continuous. Centre mode (clik_index = 1).
    """
    push = (contact_leg + direction) % 6
    s, ds_dt, done = kick_profile(t, PUSH_TIME, ROLL_SETTLE_TIME)
    targets, velocities = one_shell_moves(push, push_goal(push, PUSH_RADIAL, PUSH_OPENING), s, ds_dt)
    return targets, velocities, done


def tip_targets(t):
    """Not in [1]. Kick the upright sphere onto its side ([V] 01:51-01:56).

    Shell ROLL_KICK_LEG opens like a petal and its tip pushes the ground below
    the flat face; the robot falls towards the opposite sector, which becomes
    the first contact. Returns (targets, velocities, done, contact_leg).
    """
    kick = kinematic_laws.ROLL_KICK_LEG
    s, ds_dt, done = kick_profile(t, TIP_PUSH_TIME, TIP_HOLD_TIME)
    targets, velocities = one_shell_moves(kick, push_goal(kick, TIP_RADIAL, TIP_OPENING), s, ds_dt)
    return targets, velocities, done, (kick + 3) % 6


def right_upper_angle(t):
    """Not in [1]. up_angle of the upper shells while standing up ([V] ~02:12-02:16), and done.

    0 -> 1 (open) in RIGHT_OPEN_TIME, hold RIGHT_HOLD_TIME, 1 -> 0 again; the
    lower shells stay closed. up_quote stays 1, as the closing sequence left it.
    """
    s, _, done = kick_profile(t, RIGHT_OPEN_TIME, RIGHT_HOLD_TIME)
    return s, done


# bottom legs trajectories for making robot open
def bottom_opening_tiptoes(leg_j, is_first_step, tau, q1, q1_radial):

    x_start = 41
    y_start = -120

    if is_first_step:
        resting_legs = [0, 2, 4]
        moving_legs = [1, 3, 5]
    else:
        resting_legs = [1, 3, 5]
        moving_legs = [0, 2, 4]

    l_01_x = 100.        # value temporary changed for better equations behaviour

    # these feet will be kept to the ground "pushing backward"
    if leg_j in resting_legs and is_first_step:

        posx = x_start*cos(leg_j*pi/3) - y_start*sin(leg_j*pi/3)
        posy = x_start*sin(leg_j*pi/3) + y_start*cos(leg_j*pi/3)
        posz = height*tau - 182*(1-tau)

    # these feet will advance
    elif leg_j in moving_legs and is_first_step:

        posx = (dist - l_01_x * (1-cos(q1))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height + Z_STEP_RAISE * sin((tau)*pi)

    # these feet will be kept to the ground "pushing backward"
    elif leg_j in resting_legs and not is_first_step:

        posx = (dist - l_01_x * (1-cos(q1))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height

    # these feet will advance
    elif leg_j in moving_legs and not is_first_step:

        posx = (dist - l_01_x * (1-cos(q1))) * cos(2*leg_j*pi/6 + q1 * q1_radial) - l_23_z*sin(2*leg_j*pi/6 + q1 * q1_radial)
        posy = (dist - l_01_x * (1-cos(q1))) * sin(2*leg_j*pi/6 + q1 * q1_radial) + l_23_z*cos(2*leg_j*pi/6 + q1 * q1_radial)
        posz = height + Z_STEP_RAISE * sin((tau)*pi)

    else:

        raise Exception('left_step: leg_j must be in [1-6]')

    final_position = np.array([posx, posy, posz])                       # filled by this function
    start_position = np.array(actual_feet[3*leg_j : 3*leg_j + 3])       # filled by actual_feet callback

    if leg_j in moving_legs:

        # convex combination of initial and final state
        current_position = start_position[0:2] * (1-tau) + final_position[0:2] * tau
        current_position = np.append(current_position, posz)

    else:

        current_position = np.array([posx, posy, posz])

    l_01_x = 120.

    return current_position


# bottom legs velocities for making robot open
def bottom_opening_tiptoes_velocities(leg_j, is_first_step, tau):

    x_start = 19.5
    y_start = -53.5
    x_final = 35.2
    y_final = -120

    if is_first_step:
        resting_legs = [0, 2, 4]
        moving_legs = [1, 3, 5]
    else:
        resting_legs = [1, 3, 5]
        moving_legs = [0, 2, 4]

    # these feet will be kept to the ground "pushing backward"
    if leg_j in resting_legs and is_first_step:

        final_velocity = np.array([0, 0, 0])

    # these feet will advance
    elif leg_j in moving_legs and is_first_step:

        final_velocity = np.array([x_final*cos(leg_j*pi/3)-y_final*sin(leg_j*pi/3), y_final*cos(leg_j*pi/3)+x_final*sin(leg_j*pi/3), Z_STEP_RAISE*cos(pi*tau)]) - np.array([x_start*cos(leg_j*pi/3)-y_start*sin(leg_j*pi/3), y_start*cos(leg_j*pi/3)+x_start*sin(leg_j*pi/3), 0])

    # these feet will be kept to the ground "pushing backward"
    elif leg_j in resting_legs and not is_first_step:

        final_velocity = np.array([0, 0, 0])

    # these feet will advance
    elif leg_j in moving_legs and not is_first_step:

        final_velocity = np.array([x_final*cos(leg_j*pi/3)-y_final*sin(leg_j*pi/3), y_final*cos(leg_j*pi/3)+x_final*sin(leg_j*pi/3), Z_STEP_RAISE*cos(pi*tau)]) - np.array([x_start*cos(leg_j*pi/3)-y_start*sin(leg_j*pi/3), y_start*cos(leg_j*pi/3)+x_start*sin(leg_j*pi/3), 0])

    else:

        raise Exception('left_step: leg_j must be in [1-6]')

    return final_velocity

# ---------------------------------------------- callbacks ----------------------------------------------
# callback for /cmd_vel topic listener
def on_move_update(msg):

    global is_moving, roll_direction, last_cmd
    last_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
    update_speed_fractions()
    is_moving = bool(msg.linear.x or msg.linear.y or msg.angular.z)
    roll_direction = int(np.sign(msg.linear.x))   # shell mode only uses the sign of the forward speed


def update_speed_fractions():
    # last /cmd_vel -> fractions of the active style's full stride (normal: MAX_LINEAR_MPS, MAX_YAW_RAD_S)
    global forward_speed_perc, lateral_speed_perc, rotation_speed_perc
    # The URDF mounts leg 1 at +60 degrees in base_link. Its analytic IK
    # describes this leg at zero degrees. Rotate the body command into IK axes.
    vx, vy, wz = style_selector.active.speed_fractions(*last_cmd)
    forward_speed_perc = cos(pi/3) * vx + sin(pi/3) * vy
    lateral_speed_perc = -sin(pi/3) * vx + cos(pi/3) * vy
    rotation_speed_perc = wz


# callback for /gait_style topic listener: fast | normal | steady | careful
def gait_style_update(msg):
    if not style_selector.request(msg.data):
        rospy.logwarn("trajectory_handler: unknown gait style '%s' (known: %s)"
                      % (msg.data, ', '.join(gait_styles.STYLE_ORDER)))


# callback for /mode topic listener
def mode_update(mode_msg):

    global mode, shell_open_request
    mode_received = mode_msg.data

    if mode == "hexapod" and mode_received == "shell":
        style_selector.request('normal')   # the closing procedure starts from the normal stance height
        print("3...2...1...")
        time.sleep(3)    # time given in order the robot to stop his movements, if any
        mode = "to_shell"
    elif mode == "shell" and mode_received == "hexapod":
        if shell_phase != "hold":
            shell_open_request = True   # lying on the side: the shell branch stands up first (phase "right")
            return
        print("3...2...1...")
        time.sleep(3)    # time given in order the robot to stop his movements, if any
        mode = "to_hexapod"


# callback for /des_pose topic listener
def pose_update(pose_msg):

    global phi, theta, psi
    phi = pose_msg.phi
    theta = pose_msg.theta
    psi = pose_msg.psi


# callback for /actual_feet topic listener
def actual_feet_update(actual_feet_msg):

    global actual_feet
    actual_feet = actual_feet_msg.data


# callback for /actual_centers topic listener
def actual_centers_update(actual_centers_msg):

    global actual_centers
    values = np.asarray(actual_centers_msg.data, dtype=float)
    if values.shape == (24,) and np.isfinite(values).all():
        actual_centers = values.reshape(6, 4)


# callback for /up_coord topic listener
def up_coord_update(up_coord_msg):

    global up_quote, up_angle
    up_coordinates = up_coord_msg.data
    up_quote = up_coordinates[0]
    up_angle = up_coordinates[1]

#add useful function
def enforceLimits(val, max_val, min_val=None):
    if min_val is None:
        min_val = -max_val
    return max(min(val, max_val), min_val)
#add end

#add get gazebo pose
def model_pose_callback(data):
    global current_yaw  # Declare the global variable
    try:
        model_index = data.name.index('shellbot')
        orientation = data.pose[model_index].orientation

        # Convert quaternion to Euler angles
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(quaternion)

        current_yaw = yaw  # Update the global variable with the current yaw
        #rospy.loginfo(f"Robot yaw: {current_yaw}")
    except ValueError:
        rospy.logerr("Model 'shellbot' not found in Gazebo.")
    except Exception as e:
        rospy.logerr(f"Error processing model pose: {e}")
# add end

# -------------------------------------------------------------------------------------------------------


if __name__ == "__main__":

    rospy.init_node('trajectory_handler', anonymous = False)
    
    rospy.Subscriber('cmd_vel', Twist, on_move_update)
    rospy.Subscriber('gait_style', String, gait_style_update)
    rospy.Subscriber('mode', String, mode_update)
    rospy.Subscriber('actual_feet', Float64MultiArray, actual_feet_update)
    rospy.Subscriber('des_pose', Pose, pose_update)
    rospy.Subscriber('up_coord', Float64MultiArray, up_coord_update)
    rospy.Subscriber('actual_centers', Float64MultiArray, actual_centers_update)

    # add sub to gazebo's model/pose
    rospy.Subscriber('/gazebo/model_states', ModelStates, model_pose_callback)
    #add end

    mode_state_pub = rospy.Publisher('mode_state', String, queue_size = 1, latch = True)   # current mode, for mode_manager
    style_state_pub = rospy.Publisher('gait_style_state', String, queue_size = 1, latch = True)   # active gait style
    style_state_pub.publish(String(data=style_selector.active.name))
    des_feet_pub = rospy.Publisher('des_feet_position', Float64MultiArray, queue_size = 1)
    des_feet_vel_pub = rospy.Publisher('des_feet_velocity', Float64MultiArray, queue_size = 1)
    des_upper_pos_pub = rospy.Publisher('des_upper_positions', Float64MultiArray, queue_size = 1)
    theta1_pub = rospy.Publisher('theta1', Float64, queue_size = 1)
    clik_index_pub = rospy.Publisher('clik_index', Float64, queue_size = 1)

    # initializations
    start_velocity = np.zeros(6 * 3).reshape(6, 3)      # lower legs joint velocities
    tau = 0.                                            # normalized time interval [0, .. , 1]
    q1 = 0                                              # central gear motor position
    closure_step = 0                                    # starting step of closing procedure
    opening_step = 1                                    # starting step of opening procedure
    is_first_step = True
    m = 1
    q1_old = 0.
    q1_radial = 0.72
    q1_radial_2 = 1.7
    current_up_quote = 0
    current_up_angle = 0
    clik_index = 0                                      # value for choosing correct clik inversion to be performed: 0 --> bottom tips | 1 --> bottom centers
    published_mode = None                               # last mode sent on /mode_state
    roll_t = 0.                                         # [s] time inside the current tip / roll step / right phase
    contact_leg = None                                  # 0-based leg whose sector touches the ground (on the side)
    step_direction = 0                                  # direction of the roll step in progress
    logged_phase = shell_phase                          # last phase written to the log

    # motion range upper legs
    z_up = h1 - r2*cos(epsilon) - xsup*cos(delta+epsilon) - ysup*sin(delta+epsilon) + sqrt(ls1**2 - ((d1+2*ysup*cos(delta+epsilon)-2*r2*sin(epsilon)-2*xsup*sin(delta+epsilon))**2)/4)
    z_down = h1 - r2*cos(epsilon) - xsup*cos(delta+epsilon) - ysup*sin(delta+epsilon) - sqrt(ls1**2 - ((d1+2*ysup*cos(delta+epsilon)-2*r2*sin(epsilon)-2*xsup*sin(delta+epsilon))**2)/4)
    theta_close = pi/2
    theta_open = pi/3

    actual_t = rospy.Time.now()     # current time
    rate = rospy.Rate(1 / DT)       # [Hz] publication frequency

    print("trajectory_handler is online at rate {}Hz.".format(1 / DT))

    try:

        while not rospy.is_shutdown():

            prev_t = actual_t                                                        # previous time refreshing
            actual_t = rospy.Time.now()                                              # current time refreshing
            real_dt = (actual_t - prev_t).secs + (actual_t - prev_t).nsecs * 1.0e-9  # [s] - time elapsed in current step

            if mode != published_mode:                                               # tell the rest of the graph when the mode changes
                mode_state_pub.publish(String(data=mode))
                published_mode = mode
            
            # ------------------------------ hexapod mode ------------------------------
            if mode == "hexapod":

                # rest condition
                if gait_state == 0 and (not is_moving or actual_feet is None):

                    if style_selector.apply_pending() is not None:     # standing still is a cycle boundary
                        update_speed_fractions()
                        style_state_pub.publish(String(data=style_selector.active.name))
                        rospy.loginfo("gait style -> %r" % style_selector.active)
                    dz_goal = style_selector.active.body_dz_mm         # ramp the body height while standing
                    body_dz += np.clip(dz_goal - body_dz, -BODY_DZ_RATE * max(0., real_dt), BODY_DZ_RATE * max(0., real_dt))

                    for leg_j in range(1, 7):

                        # still robot trajectories
                        x_still = dist * cos(2*(leg_j-1)*pi/6) - l_23_z * sin(2*(leg_j-1)*pi/6)
                        y_still = l_23_z * cos(2*(leg_j-1)*pi/6) + dist * sin(2*(leg_j-1)*pi/6)
                        z_still = height - body_dz + x_still * tan(theta) + y_still * tan(psi)

                        des_feet_position[(leg_j-1),0:3] = np.array([x_still, y_still, z_still])    # fills des_feet_position with rest conditions
                        des_feet_velocity[(leg_j-1),0:3] = np.array([0, 0, 0])                      # fills des_feet_velocity with rest conditions

                    gait_state = 0

                # general moving in hexapod mode
                else:
                    if tau == 0.:
                        if style_selector.apply_pending() is not None:     # switch styles between steps only
                            update_speed_fractions()
                            style_state_pub.publish(String(data=style_selector.active.name))
                            rospy.loginfo("gait style -> %r" % style_selector.active)
                        style = style_selector.active                      # fixed for the whole step
                        if gait_state == 0:
                            gait_state = 1
                            desired_yaw = current_yaw
                        start_position = np.array(actual_feet).reshape(6, 3)
                        if rotation_speed_perc:
                            desired_yaw = current_yaw
                            turn = rotation_speed_perc
                        else:
                            # full heading correction in one step, at most 0.4 of the turn stride
                            # (normal: 2 * turn_half_rad == kinematic_laws.MAX_YAW_RAD_S)
                            error = (desired_yaw - current_yaw + pi) % (2*pi) - pi
                            turn = np.clip(error / (2 * style.turn_half_rad), -0.4, 0.4)
                        endpoints = [
                            gait_endpoint(leg, (leg % 2 == 1) == (gait_state == 1),
                                          forward_speed_perc, lateral_speed_perc, turn, style)
                            for leg in range(1, 7)
                        ]
                    tau = min(1., tau + max(0., real_dt) / style.step_time)
                    for i in range(6):
                        swing = (i % 2 == 1) == (gait_state == 1)
                        position, velocity = gait_sample(start_position[i], endpoints[i], swing, tau, style)
                        des_feet_position[i, :3] = position
                        des_feet_velocity[i, :3] = velocity
                    if tau >= 1.:
                        gait_state = -gait_state if is_moving else 0
                        tau = 0.
                        body_dz = style.body_dz_mm                         # the step carried the body there

                des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                theta1_msg.data = 0

                # upper legs positions trajectories
                des_up_position, des_up_angle = upper_trajectories(up_quote, up_angle)


            # ------------------------------ closing procedure ------------------------------
            elif mode == "to_shell":

                # step 0 - make upper legs close and go up
                if closure_step == 0:
                    
                    tau += real_dt / GAIT_STEP_TIME     # current time in normalized time interval

                    up_angle = up_angle * (1 - tau)
                    up_quote = up_quote * (1 - tau) + tau

                    if  up_angle <= 0.1 and up_quote > 0.95:
                        up_angle = 0
                        up_quote = 1
                        tau = 0
                        closure_step = 1

                    des_up_position, des_up_angle = upper_trajectories(up_quote, up_angle)
                    des_upper_positions_msg.data = [des_up_position, des_up_angle]
                    des_upper_pos_pub.publish(des_upper_positions_msg)

                # step 1 - make folding fan close
                elif closure_step == 1:

                    if m == 5:
                        closure_step = 3
                    
                    q1 -= 0.05  # q1 closing step
                    q1_radial = 0.63 + 0.025 * m
                                        
                    for leg_j in range(1, 7):

                            # still robot trajectories
                            x_still = (dist - l_01_x * (1-cos(q1_old))) * cos(2*(leg_j-1)*pi/6 + q1 * q1_radial) - l_23_z*sin(2*(leg_j-1)*pi/6 + q1 * q1_radial)
                            y_still = (dist - l_01_x * (1-cos(q1_old))) * sin(2*(leg_j-1)*pi/6 + q1 * q1_radial) + l_23_z*cos(2*(leg_j-1)*pi/6 + q1 * q1_radial)
                            z_still = height

                            des_feet_position[(leg_j-1),0:3] = np.array([x_still, y_still, z_still])    # fills des_feet_position with rest conditions
                            des_feet_velocity[(leg_j-1),0:3] = np.array([0, 0, 0])                      # fills des_feet_velocity with rest conditions
                    
                    # q1 should be 118 degrees for full closure, here he gets closer to that value
                    if q1 <= -1.95 * m/4:
                        closure_step = 2

                    des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                    des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                    theta1_msg.data = q1
                    des_feet_pub.publish(des_feet_msg)
                    des_feet_vel_pub.publish(des_feet_vel_msg)
                    theta1_pub.publish(theta1_msg)

                # step 2 - make bottom legs move and center
                elif closure_step == 2:

                    tau += real_dt / GAIT_STEP_TIME
                    q1_radial = 0.63 + 0.025 * m

                    for leg_j in range(1, 7):
                        des_feet_position[(leg_j-1),0:3] = bottom_closure_positions((leg_j-1), is_first_step, tau, q1, q1_old, q1_radial)
                        des_feet_velocity[(leg_j-1),0:3] = np.array([0, 0, 0])

                    if tau >= 1 and is_first_step:
                        is_first_step = False
                        tau = 0

                    elif tau >= 1 and not is_first_step:
                        is_first_step = True
                        tau = 0
                        closure_step = 1
                        m += 1
                        q1_old = q1

                    des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                    des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                    theta1_msg.data = q1
                    clik_index_msg.data = clik_index
                    des_feet_pub.publish(des_feet_msg)
                    des_feet_vel_pub.publish(des_feet_vel_msg)
                    theta1_pub.publish(theta1_msg)

                # step 3 - make upper legs close and go down
                elif closure_step == 3:

                    tau += real_dt / GAIT_STEP_TIME
                    up_quote = (1 - tau)

                    if tau > 1:
                        tau = 0
                        up_quote = 0
                        closure_step = 4

                    des_up_position, des_up_angle = upper_trajectories(up_quote, 0)
                    des_upper_positions_msg.data = [des_up_position, des_up_angle]
                    des_upper_pos_pub.publish(des_upper_positions_msg)
                
                # full robot closing
                elif closure_step == 4:

                    if tau == 0:
                        if actual_centers is None:
                            rate.sleep()
                            continue
                        center_start = actual_centers.copy()

                    dtau_dt = 1 / (GAIT_STEP_TIME * 2)                      # tau runs 0 -> 1 in 2 s
                    tau += real_dt * dtau_dt
                    s = smooth(min(tau, 1.))                                 # min(): never overshoot on the last tick
                    ds_dt = smooth_rate(min(tau, 1.)) * dtau_dt              # chain rule: ds/dt = ds/dtau * dtau/dt
                    moving_legs = [1, 3, 5] if is_first_step else [0, 2, 4]

                    for leg_j in range(6):                                   # 0-based here
                        goal = closed_center(leg_j)
                        if leg_j in moving_legs:
                            des_feet_position[leg_j, :] = shell_center_pose(center_start[leg_j], goal, s)
                            des_feet_velocity[leg_j, :] = shell_center_velocity(center_start[leg_j], goal, s, ds_dt)
                        else:
                            des_feet_position[leg_j, :] = center_start[leg_j] if is_first_step else goal
                            des_feet_velocity[leg_j, :] = 0

                    if tau >= 1 and is_first_step:
                        is_first_step = False
                        tau = 0

                    elif tau >= 1 and not is_first_step:
                        tau = 0
                        closure_step = 5
                    
                    clik_index = 1

                    des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                    des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                    theta1_msg.data = q1
                    
                    des_feet_pub.publish(des_feet_msg)
                    des_feet_vel_pub.publish(des_feet_vel_msg)
                    clik_index_msg.data = clik_index
                    clik_index_pub.publish(clik_index_msg)
                    theta1_pub.publish(theta1_msg)

                # final step, go to shell mode
                elif closure_step == 5:

                    mode = "shell"
                    is_first_step = False
                    closure_step = 0        # ready for the next closing
                    opening_step = 1        # ready for the opening
                    print("shell mode")
                    
            # ------------------------------ opening procedure ------------------------------
            elif mode == "to_hexapod":

                # step 0 - make upper legs open - TODO: se ne può fare a meno #############################################
                # if opening_step == 0:

                #     tau += real_dt / GAIT_STEP_TIME
                #     up_angle = tau

                #     if tau > 1:
                #         tau = 0
                #         up_angle = 1
                #         opening_step = 1

                #     for leg_j in range(1, 7):
                #         des_feet_position[(leg_j-1),:] = np.array([radius*(1-cos(0.2))*cos(-72*pi/180 + (leg_j-1)*pi/3), radius*(1-cos(0.2))*sin(-72*pi/180 + (leg_j-1)*pi/3), -72*pi/180 + (leg_j-1)*pi/3, 2*pi+0.1])
                #         des_feet_velocity[(leg_j-1),:] = np.array([0, 0, 0, 0])

                #     des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                #     des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                #     des_feet_pub.publish(des_feet_msg)
                #     des_feet_vel_pub.publish(des_feet_vel_msg)

                #     des_up_position, des_up_angle = upper_trajectories(0, up_angle)
                #     des_upper_positions_msg.data = [des_up_position, des_up_angle]
                #     des_upper_pos_pub.publish(des_upper_positions_msg)
                ################################################################################################

                # step 1 - make bottom legs open and make the robot lift
                if opening_step == 1:

                    if tau == 0:
                        if actual_centers is None:
                            rate.sleep()
                            continue
                        center_start = actual_centers.copy()

                    dtau_dt = 1 / (GAIT_STEP_TIME * 2)
                    tau += real_dt * dtau_dt
                    s = smooth(min(tau, 1.))
                    ds_dt = smooth_rate(min(tau, 1.)) * dtau_dt
                    moving_legs = [1, 3, 5] if not is_first_step else [0, 2, 4]     # opening starts with is_first_step = False

                    for leg_j in range(6):
                        goal = open_center(leg_j)
                        if leg_j in moving_legs:
                            des_feet_position[leg_j, :] = shell_center_pose(center_start[leg_j], goal, s)
                            des_feet_velocity[leg_j, :] = shell_center_velocity(center_start[leg_j], goal, s, ds_dt)
                        else:
                            des_feet_position[leg_j, :] = center_start[leg_j] if not is_first_step else goal
                            des_feet_velocity[leg_j, :] = 0

                    if tau >= 1 and not is_first_step:
                        is_first_step = True
                        tau = 0

                    elif tau >= 1 and is_first_step:
                        tau = 0
                        is_first_step = True
                        opening_step = 2

                    des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                    des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                    theta1_msg.data = q1
                    
                    des_feet_pub.publish(des_feet_msg)
                    des_feet_vel_pub.publish(des_feet_vel_msg)
                    clik_index_msg.data = clik_index
                    clik_index_pub.publish(clik_index_msg)
                    theta1_pub.publish(theta1_msg)

                # step 2 - make the robot reach a suitable position to start opening at small steps (reverse of closing)
                elif opening_step == 2:

                    m = 4 
                    tau += real_dt / GAIT_STEP_TIME
                    q1_radial = 0.63 + 0.025 * m
                    q1 = -1.95

                    for leg_j in range(1, 7):
                        des_feet_position[(leg_j-1),0:3] = bottom_opening_tiptoes(leg_j-1, is_first_step, tau, q1, q1_radial)
                        des_feet_velocity[(leg_j-1),0:3] = np.array([0, 0, 0])

                    if tau >= 1 and is_first_step:
                        is_first_step = False
                        tau = 0

                    elif tau >= 1 and not is_first_step:
                        tau = 0
                        is_first_step = False
                        opening_step = 3

                    clik_index = 0
                    clik_index_msg.data = clik_index
                    clik_index_pub.publish(clik_index_msg)

                    des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                    des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                    theta1_msg.data = q1
                    
                    des_feet_pub.publish(des_feet_msg)
                    des_feet_vel_pub.publish(des_feet_vel_msg)
                    theta1_pub.publish(theta1_msg)

                # step 3 - make upper legs lift to hexapod standard position
                elif opening_step == 3:

                    tau += real_dt / GAIT_STEP_TIME
                    up_quote = tau

                    if tau > 1:
                        tau = 0
                        up_quote = 1
                        m = 4
                        opening_step = 4

                    des_up_position, des_up_angle = upper_trajectories(up_quote, 0)
                    des_upper_positions_msg.data = [des_up_position, des_up_angle]
                    des_upper_pos_pub.publish(des_upper_positions_msg)

                # step 4 - make bottom legs move and center
                elif opening_step == 4:

                    tau += real_dt / GAIT_STEP_TIME
                    q1_radial = 0.63 + 0.025 * m
                    q1_new = -1.95 * (m-1)/4

                    for leg_j in range(1, 7):
                        des_feet_position[(leg_j-1),0:3] = bottom_closure_positions(leg_j-1, is_first_step, tau, q1, q1_new, q1_radial)
                        des_feet_velocity[(leg_j-1),0:3] = np.array([0, 0, 0])

                    if tau >= 1 and is_first_step:
                        is_first_step = False
                        tau = 0

                    elif tau >= 1 and not is_first_step:
                        is_first_step = True
                        tau = 0
                        opening_step = 5
                        m -= 1
                        # q1_old = q1

                    des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                    des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                    theta1_msg.data = q1
                    clik_index_msg.data = clik_index
                    des_feet_pub.publish(des_feet_msg)
                    des_feet_vel_pub.publish(des_feet_vel_msg)
                    theta1_pub.publish(theta1_msg)
                
                # step 5 - make folding fan open
                elif opening_step == 5:

                    if m == 0:
                        q1 = 0
                        opening_step = 6

                    else:
                        q1 += 0.05  # q1 opening step
                        q1_radial = 0.63 + 0.025 * m
                                            
                        for leg_j in range(1, 7):

                                # still robot trajectories
                                x_still = (dist - l_01_x * (1-cos(q1))) * cos(2*(leg_j-1)*pi/6 + q1 * q1_radial) - l_23_z*sin(2*(leg_j-1)*pi/6 + q1 * q1_radial)
                                y_still = (dist - l_01_x * (1-cos(q1))) * sin(2*(leg_j-1)*pi/6 + q1 * q1_radial) + l_23_z*cos(2*(leg_j-1)*pi/6 + q1 * q1_radial)
                                z_still = height

                                des_feet_position[(leg_j-1),0:3] = np.array([x_still, y_still, z_still])    # fills des_feet_position with rest conditions
                                des_feet_velocity[(leg_j-1),0:3] = np.array([0, 0, 0])                      # fills des_feet_velocity with rest conditions
                        
                        # q1 should be 118 degrees for full closure, here he gets closer to that value
                        if q1 >= q1_new:
                            opening_step = 4

                        des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                        des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)
                        theta1_msg.data = q1
                        des_feet_pub.publish(des_feet_msg)
                        des_feet_vel_pub.publish(des_feet_vel_msg)
                        theta1_pub.publish(theta1_msg)

                # final step, go to hexapod mode
                elif opening_step == 6:

                    mode = "hexapod"
                    opening_step = 1        # ready for the next opening
                    closure_step = 0        # ready for the next closing
                    m = 1
                    q1 = 0.
                    q1_old = 0.
                    tau = 0.
                    is_first_step = True


            # ------------------------------ shell mode ------------------------------
            elif mode == "shell":

                # rolling gait, see the "shell rolling gait" section (clik_index stays 1)
                roll_t += max(0., real_dt)
                targets = np.array([closed_center(j) for j in range(6)])
                velocities = np.zeros((6, 4))

                if shell_phase == "hold":                   # upright: wait for a roll command
                    roll_t = 0.
                    if roll_direction != 0:
                        shell_phase = "tip"

                elif shell_phase == "tip":                  # kick onto the side
                    targets, velocities, done, contact_leg = tip_targets(roll_t)
                    if done:
                        shell_phase, roll_t = "side", 0.

                elif shell_phase == "side":                 # lying, shells closed
                    roll_t = 0.
                    if shell_open_request:
                        shell_phase = "right"
                    elif roll_direction != 0:
                        shell_phase, step_direction = "roll", roll_direction

                elif shell_phase == "roll":                 # one sector per step
                    targets, velocities, done = roll_step_targets(contact_leg, step_direction, roll_t)
                    if done:
                        contact_leg = next_contact_leg(contact_leg, step_direction)
                        shell_phase, roll_t = "side", 0.

                elif shell_phase == "right":                # stand up, then open
                    angle, done = right_upper_angle(roll_t)
                    des_up_position, des_up_angle = upper_trajectories(1., angle)
                    if done:
                        shell_phase, roll_t, shell_open_request = "hold", 0., False
                        contact_leg = None
                        mode = "to_hexapod"

                des_feet_position[:, :] = targets
                des_feet_velocity[:, :] = velocities
                if shell_phase != logged_phase:
                    rospy.loginfo("shell phase: %s -> %s (contact leg %s)", logged_phase, shell_phase, contact_leg)
                    logged_phase = shell_phase

                des_feet_msg.data = kinematic_laws.flatten(des_feet_position)
                des_feet_vel_msg.data = kinematic_laws.flatten(des_feet_velocity)


            # data publishing - TODO questi potrebbero essere tolti
            des_feet_pub.publish(des_feet_msg)
            des_feet_vel_pub.publish(des_feet_vel_msg)
            theta1_pub.publish(theta1_msg)
            clik_index_msg.data = clik_index
            des_upper_positions_msg.data = [des_up_position, des_up_angle]
            des_upper_pos_pub.publish(des_upper_positions_msg)
            clik_index_pub.publish(clik_index_msg)

            # print("[Evaluation time: %s ms]\n" % (time.time() - start_time)*1000)
            # it seems to run at ~2ns per loop
            rate.sleep()

    except rospy.ROSInterruptException:
        pass