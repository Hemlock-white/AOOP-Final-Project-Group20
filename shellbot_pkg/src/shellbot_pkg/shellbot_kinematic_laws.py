#!/usr/bin/env python3

# --------- Kinematics library ---------

from math import pi, cos, sin, asin, atan2
import numpy as np
from shellbot_pkg.custom_iDynTree import vectorize

# A supporting foot travels from one end of its stride to the other.
GAIT_STEP_TIME = 1.0                    # seconds per tripod support phase
STRIDE_HALF_MM = 30.0
TURN_HALF_RAD = pi / 20
MAX_LINEAR_MPS = 2 * STRIDE_HALF_MM / (1000 * GAIT_STEP_TIME)
MAX_YAW_RAD_S = 2 * TURN_HALF_RAD / GAIT_STEP_TIME

# robot parameters (M indicates parameters modified from first robot design)
STARTING_Z = 0.                 # [mm]  initial body quote
l_o0_z = -29.                   # [mm]  h0
l_o0_x = 66.                    # [mm]  d0/2
l_01_x = 120.                   # [mm]  l1
# l_01_z = 0                      [mm]  h1
l_12_z = -24.25                 # [mm]  h2
l_12_x = 33.5                   # [mm]  l2  # M
l_23_x = 40.                    # [mm]  l3  # M
l_23_z = 24.25                  # [mm]  h3
l_34_x = 112.                   # [mm]  l4  # M
xinf = 42.                      # [mm]      # M
yinf = -23.6                    # [mm]      # M
r1 = 150.                       # [mm]      # M
alpha = (85 + 11) * pi / 180
beta = 38 * pi / 180                        # M
delta = 90 * pi / 180
epsilon = 75 * pi / 180
r2 = 150.                                   # M
xsup = 10.75
ysup = -19.
ls1 = 65.                                   # M
d1 = 153.5
h1_sup = 63.5
radius = 165.                   # mm - closed robot radius

# noticeable joint angles
theta_1_open = 0.
theta_1_close = 0.
theta_2_still = 0 * pi / 180
theta_3_still = 0 * pi / 180
theta_4_still = 0 * pi / 180
theta_u_1_close = 0 * pi / 180
theta_u_2_close = 0 * pi / 180

# offset motors variables - WARNING: must be coherent with URDF values
theta_1_offset = 0.
theta_2_offset = 0.
theta_3_offset = -3.5 * pi / 180
theta_4_offset = 88 * pi / 180
theta_1u_offset = 0.67
theta_2u_offset = 1.16

# bottom legs direct kinematics
def f_bottom(leg_num, q1, q2, q3, q4):

    x_feedback = l_23_z*cos((1+2*leg_num)*pi/6+q1+q2) + l_o0_x*sin((1+2*leg_num)*pi/6) + l_01_x*sin((1+2*leg_num)*pi/6+q1) + (l_12_x + l_23_x*cos(q3) + l_34_x*cos(q3 + q4))*sin((1+2*leg_num)*pi/6+q1+q2)
    y_feedback = -l_o0_x*cos((1+2*leg_num)*pi/6) - l_01_x*cos((1+2*leg_num)*pi/6+q1) - cos((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+l_34_x*cos(q3+q4)) + l_23_z*sin((1+2*leg_num)*pi/6+q1+q2)
    z_feedback = l_o0_z + l_12_z - l_23_x*sin(q3) - l_34_x*sin(q3+q4)
    psi_feedback = -pi/3 + leg_num*pi/3 + q1 + q2
    theta_feedback = q3 + q4
    phi_feedback = 0

    pose_feedback = vectorize([x_feedback, y_feedback, z_feedback, psi_feedback, theta_feedback, phi_feedback])
    return pose_feedback

# upper legs direct kinematics
def f_upper(q1, q2):

    x_feedback = d1/2 + ls1 * cos(q1) + xsup * cos(q1 + q2) + r2 * cos(delta + q1 + q2) - ysup * sin(q1 + q2) 
    z_feedback = h1_sup + ysup * cos(q1 + q2) + ls1 * sin(q1) + xsup * sin(q1 + q2) + r2 * sin(delta + q1 + q2)
    angle_feedback = q1 + q2 + epsilon + delta

    up_feedback = vectorize([x_feedback, z_feedback, angle_feedback])

    return up_feedback

# robot center direct kinematics
def f_center(leg_num, q1, q2, q3, q4):

    # to be set to 0 mm for robot closure
    x_feedback = l_23_z*cos((1+2*leg_num)*pi/6+q1+q2) + l_o0_x*sin((1+2*leg_num)*pi/6) + l_01_x*sin((1+2*leg_num)*pi/6+q1) + sin((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+xinf*cos(q3+q4)+r1*cos(alpha+q3+q4)-yinf*sin(q3+q4))
    # to be set to 0 mm for robot closure
    y_feedback = -l_o0_x*cos((1+2*leg_num)*pi/6)-l_01_x*cos((1+2*leg_num)*pi/6+q1)+l_23_z*sin((1+2*leg_num)*pi/6+q1+q2)-cos((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+xinf*cos(q3+q4)+r1*cos(alpha+q3+q4)-yinf*sin(q3+q4))
    z_feedback = l_o0_z + l_12_z + (-yinf)*cos(q3+q4) - l_23_x*sin(q3) - xinf*sin(q3+q4) - r1*sin(alpha+q3+q4)
    phi_feedback = -pi/3+leg_num*pi/3+q1+q2             # to be set to -72 degrees for robot closure
    theta_feedback = q3 + q4 + alpha + beta + pi/2      # to be set to 360 degrees for robot closure
    psi_feedback = 0

    center_feedback = vectorize([x_feedback, y_feedback, z_feedback, phi_feedback, theta_feedback, psi_feedback])

    return center_feedback

# jacobian - bottom legs end effector (3x3)
def qbj_jacob(leg_num_j, joint_angles_j):

    q1 = joint_angles_j[0]
    q2 = joint_angles_j[1]
    q3 = joint_angles_j[2]
    q4 = joint_angles_j[3]
    leg_num = leg_num_j

    J = [[cos((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+l_34_x*cos(q3+q4))-l_23_z*sin((1+2*leg_num)*pi/6+q1+q2), -sin((1+2*leg_num)*pi/6+q1+q2)*(l_23_x*sin(q3)+l_34_x*sin(q3+q4)), -l_34_x*sin((1+2*leg_num)*pi/6+q1+q2)*sin(q3+q4)],
         [l_23_z*cos((1+2*leg_num)*pi/6+q1+q2)+(l_12_x+l_23_x*cos(q3)+l_34_x*cos(q3+q4))*sin((1+2*leg_num)*pi/6+q1+q2), cos((1+2*leg_num)*pi/6+q1+q2)*(l_23_x*sin(q3)+l_34_x*sin(q3+q4)), l_34_x*cos((1+2*leg_num)*pi/6+q1+q2)*sin(q3+q4)],
         [0, -l_23_x*cos(q3)-l_34_x*cos(q3+q4), -l_34_x*cos(q3+q4)]]

    J_a_inv = np.linalg.inv(J)

    return J_a_inv

# jacobian - robot center (6x4)
def centerj_jacob(leg_num_j, joint_angles_j):

    q1 = joint_angles_j[0]
    q2 = joint_angles_j[1]
    q3 = joint_angles_j[2]
    q4 = joint_angles_j[3]
    leg_num = leg_num_j

    j11 = l_01_x*cos((1+2*leg_num)*pi/6+q1)-l_23_z*sin((1+2*leg_num)*pi/6+q1+q2)+cos((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+xinf*cos(q3+q4)+r1*cos(alpha+q3+q4)-yinf*sin(q3+q4))
    j12 = -l_23_z*sin((1+2*leg_num)*pi/6+q1+q2)+cos((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+xinf*cos(q3+q4)+r1*cos(alpha+q3+q4)-yinf*sin(q3+q4))
    j13 = -sin((1+2*leg_num)*pi/6+q1+q2)*(yinf*cos(q3+q4)+l_23_x*sin(q3)+xinf*sin(q3+q4)+r1*sin(alpha+q3+q4))
    j14 = -sin((1+2*leg_num)*pi/6+q1+q2)*(yinf*cos(q3+q4)+xinf*sin(q3+q4)+r1*sin(alpha+q3+q4))
    
    j21 = l_23_z*cos((1+2*leg_num)*pi/6+q1+q2)+l_01_x*sin((1+2*leg_num)*pi/6+q1)+sin((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+xinf*cos(q3+q4)+r1*cos(alpha+q3+q4)-yinf*sin(q3+q4))
    j22 = l_23_z*cos((1+2*leg_num)*pi/6+q1+q2)+sin((1+2*leg_num)*pi/6+q1+q2)*(l_12_x+l_23_x*cos(q3)+xinf*cos(q3+q4)+r1*cos(alpha+q3+q4)-yinf*sin(q3+q4))
    j23 = cos((1+2*leg_num)*pi/6+q1+q2)*(yinf*cos(q3+q4)+l_23_x*sin(q3)+xinf*sin(q3+q4)+r1*sin(alpha+q3+q4))
    j24 = cos((1+2*leg_num)*pi/6+q1+q2)*(yinf*cos(q3+q4)+xinf*sin(q3+q4)+r1*sin(alpha+q3+q4))

    j31 = 0
    j32 = 0
    j33 = -l_23_x*cos(q3)-xinf*cos(q3+q4)-r1*cos(alpha+q3+q4)+yinf*sin(q3+q4)
    j34 = -xinf*cos(q3+q4)-r1*cos(alpha+q3+q4)+yinf*sin(q3+q4)

    j41 = 1
    j42 = 1
    j43 = 0
    j44 = 0

    j51 = 0
    j52 = 0
    j53 = 1
    j54 = 1

    j61 = 0
    j62 = 0
    j63 = 0
    j64 = 0

    # full jacobian matrix
    # J = [[j11, j12, j13, j14],
    #     [j21, j22, j23, j24],
    #     [j31, j32, j33, j34],
    #     [j41, j42, j43, j44],
    #     [j51, j52, j53, j54],
    #     [j61, j62, j63, j64]]

    # squared jacobian matrix
    J = [[j11, j12, j13, j14],
        [j21, j22, j23, j24],
        [j41, j42, j43, j44],
        [j51, j52, j53, j54]]

    # inverse jacobian matrix
    J_inv = np.linalg.inv(J)

    return J_inv

# upper legs close-form kinematic inversion
def up_inversion(quote, angle):

    sum = - angle - delta - epsilon + 2*pi
    theta_1 = asin((quote - ysup * cos(sum) - xsup * sin(sum) - r2 * sin(delta + sum) - h1_sup) / ls1)
    theta_2 = sum - theta_1

    return np.array([theta_1, theta_2])

# ---- closed sphere and rolling model ----
# Rolling follows Xu et al., ICIA 2018, section IV.A.3, eq. (13)-(22) ([1]):
# the sphere lies on its side and rolls in its equatorial plane (body x-y of
# the IK frame); a shell pushing the ground behind the mass centre makes the
# gravity torque that tips it onto the next sector. [1] reduces the robot to
# six equal legs; here the same quantities come from the real legs (f_center,
# f_bottom) and the URDF masses. Lengths in mm, angles in rad, IK frame.

# masses [kg], from variables.urdf.xacro - WARNING: must be coherent with URDF values
BODY_MASS = 1.007                                   # base_chassis_m
LOWER_SHELL_MASS = 0.152                            # LB_i_4_m
LOWER_LINKS_MASS = 0.042 + 0.108 + 0.008            # LB_i_1_m + LB_i_2_m + LB_i_3_m
UPPER_LEG_MASS = 0.011 + 0.133                      # LU_i_1_m + LU_i_2_m
TOTAL_MASS = BODY_MASS + 6 * (LOWER_SHELL_MASS + LOWER_LINKS_MASS + UPPER_LEG_MASS)
GRAVITY = 9.81

# kinematic angles [q1, q2, q3, q4] of every lower leg in the closed sphere:
# the solution of closed_center (x = y = 0, theta = 2 pi), see solve_center()
CLOSED_Q = np.array([-2.0680, 0.8113, 2.4320, -0.0591])

IK_TO_BASE = pi / 3     # base_link yaw of the IK frame's x axis (leg 1 is mounted at +60 deg)

# leg whose shell kicks the upright sphere onto its side (phase "tip");
# chosen so that the rolling direction is close to base_link +x (roll_heading)
ROLL_KICK_LEG = 5

# shell rolling gait sizes (trajectory_handler); sized with test/check_shell_reach.py
TIP_RADIAL = 10.         # [mm]  kick shell: outward part of the move
TIP_OPENING = 0.4        # [rad] kick shell: theta opened (petal); tip 39 mm below the flat face
TIP_PUSH_TIME = 2.       # [s]   closed -> kick (and kick -> closed)
TIP_HOLD_TIME = 2.       # [s]   keep the kick while the robot falls over
PUSH_RADIAL = 60.        # [mm]  push shell: outward along its heading; reaches the ground beyond ~45 mm
PUSH_OPENING = 0.        # [rad] push shell: theta opened
PUSH_TIME = 1.5         # [s]   closed -> push (and back); 1 s leaves the CLIK ~10 mm behind
ROLL_SETTLE_TIME = 1.    # [s]   keep the push while the sphere tips over
RIGHT_OPEN_TIME = 2.     # [s]   upper shells open (up_angle 0 -> 1), and close again
RIGHT_HOLD_TIME = 2.     # [s]   wait for the sphere to stand up


def shell_heading(leg_j):
    """Outward direction of lower shell leg_j (0-based) in the closed sphere, IK frame.

    Same angle as closed_center()'s phi: -72 deg + leg_j * 60 deg. The shell's
    tip and the middle of its sector point this way.
    """
    return -72 * pi / 180 + leg_j * pi / 3


def wrap_angle(a):
    """Angle wrapped to [-pi, pi)."""
    return (a + pi) % (2 * pi) - pi


def roll_heading():
    """base_link yaw of the "forward" rolling direction after the tip.

    The kick shell lifts its side, so the sphere falls towards the opposite
    sector and its polar axis lies horizontally; it then rolls along the
    horizontal direction 90 deg from the kick shell. mode_manager turns the
    hexapod so that this direction points along the path before closing.
    """
    return wrap_angle(shell_heading(ROLL_KICK_LEG) + pi / 2 + IK_TO_BASE)


def center_pose(leg_j, q):
    """Shell-centre pose of lower leg leg_j (0-based): np.array([x, y, z, phi, theta])."""
    c = f_center(leg_j + 1, *q).ravel()
    return np.array([c[0], c[1], c[2], c[3], c[4]])


def solve_center(leg_j, target, q_start=CLOSED_Q, iterations=100, tol=1e-8):
    """Exact centre-mode IK: joint angles that put shell leg_j at target [x, y, phi, theta].

    Newton steps q += J^-1 (target - x) with the same Jacobian the CLIK of
    inverse_kinematic_server uses (centerj_jacob). Returns None if it does not
    converge (target out of reach) or the Jacobian is singular.
    """
    q = np.array(q_start, dtype=float)
    target = np.asarray(target, dtype=float)
    for _ in range(iterations):
        x = center_pose(leg_j, q)[[0, 1, 3, 4]]
        error = target - x
        if np.abs(error).max() < tol:
            return q
        try:
            q = q + centerj_jacob(leg_j + 1, q).dot(error)
        except np.linalg.LinAlgError:
            return None
    return None


def joint_limits_ok(q):
    """True if lower-leg kinematic angles q are inside the URDF joint limits.

    The motors see q - offset (theta_*_offset); limits from variables.urdf.xacro:
    q1 in [-2.5, 0], q2 and q4 in [-pi, pi], q3 in [-pi/2, pi].
    """
    m1 = q[0] - theta_1_offset
    m2 = wrap_angle(q[1] - theta_2_offset)
    m3 = wrap_angle(q[2] - theta_3_offset)
    m4 = wrap_angle(q[3] - theta_4_offset)
    return -2.5 <= m1 <= 0. and -pi <= m2 <= pi and -pi / 2 <= m3 <= pi and -pi <= m4 <= pi


def shell_mass_point(leg_j, q):
    """Approximate centroid of lower shell leg_j, body frame [mm].

    A lune of a thin hemisphere has its centroid about radius/2 from the
    sphere centre, in the middle of the lune (45 deg below the equator when
    closed). Opening the shell (theta below 2 pi) turns the lune outward by
    the same angle.
    """
    x, y, z, phi, theta = center_pose(leg_j, q)
    polar = pi / 4 + (2 * pi - theta)            # angle from straight down
    direction = np.array([sin(polar) * cos(phi), sin(polar) * sin(phi), -cos(polar)])
    return np.array([x, y, z]) + radius / 2 * direction


def mass_center(joint_angles):
    """Mass centre of the whole robot, body frame [mm] (eq. 15 of [1] with real masses).

    joint_angles: 6 x 4 lower-leg kinematic angles. Approximations: body at the
    base_link origin; each lower leg's links at its sphere centre and its shell
    at shell_mass_point(); upper shells closed, their lunes 45 deg above the
    equator (their horizontal parts cancel).
    """
    total = np.zeros(3)
    for j in range(6):
        q = joint_angles[j]
        total += LOWER_LINKS_MASS * center_pose(j, q)[:3]
        total += LOWER_SHELL_MASS * shell_mass_point(j, q)
    closed_z = center_pose(0, CLOSED_Q)[2]
    total[2] += 6 * UPPER_LEG_MASS * (closed_z + radius / 2 * cos(pi / 4))
    return total / TOTAL_MASS


def side_support(leg_j, q, down):
    """Lowest point of lower shell leg_j along `down`, for the sphere lying on its side.

    down: unit vector of gravity in the body frame, in the x-y plane. The shell
    is a piece of a sphere of `radius` around its centre (x, y, z); on the side
    its lowest part is on its equator rim, which spans heading +-30 deg.
    Returns (depth, point): depth = how far the point reaches along `down`.
    """
    x, y, z, phi, _ = center_pose(leg_j, q)
    down_angle = atan2(down[1], down[0])
    gap = wrap_angle(down_angle - phi)
    rim_angle = phi + max(-pi / 6, min(pi / 6, gap))
    point = np.array([x, y, z]) + radius * np.array([cos(rim_angle), sin(rim_angle), 0.])
    return float(point.dot(down)), point


def gravity_torque(mass_center_mm, support_mm, down, axis):
    """Gravity torque about the support point, [N m], eq. (22) of [1].

    tau = ((r_c - r_s) x M g down) . axis, positions in mm. Positive = turns
    the robot positively about `axis` (unit vector, body frame).
    """
    lever = (np.asarray(mass_center_mm) - np.asarray(support_mm)) / 1000.
    force = TOTAL_MASS * GRAVITY * np.asarray(down, dtype=float)
    return float(np.cross(lever, force).dot(axis))


# matrix flattening tool
def flatten(list_of_lists): return [el for sublist in list_of_lists for el in sublist]

if __name__ == "__main__":

    print("You can't run kinematic_laws.py directly! It's an internal utility library used by inverse_kinematic_server.py")
