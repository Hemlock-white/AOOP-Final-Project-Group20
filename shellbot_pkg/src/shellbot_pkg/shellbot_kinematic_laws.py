#!/usr/bin/env python3

# --------- Kinematics library ---------

from math import pi, cos, sin, asin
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

# ---- rolling model: Xu et al., ICIA 2018, section IV.A.3, eq. (13)-(22) ----
# [1] reduces the closed robot to six equal legs on the equator and writes the
# mass centre as a function of the leg angles. Here the same quantities come
# from the real legs: f_center() gives each lower shell's pose in the body
# frame, and the link masses come from the URDF (shell_robot_*.urdf.xacro).
# Used by trajectory_handler's rolling gait to size the swing of the contact
# shell. Rolling plane = the robot's equatorial plane (body x-y); the sphere
# lies on its side, so gravity acts inside that plane.

def ring_mass_center(joint_angles, contact_leg):
    """Mass centre of the robot in the rolling plane, in [mm].

    joint_angles: 6 x 4 lower-leg angles [q1, q2, q3, q4]; upper shells closed.
    contact_leg: 0-based leg whose sector touches the ground.
    Returns (x, y) in a frame with the origin at the contact point, y up
    (away from the ground) and x along the rolling direction, like the
    frame x1 o y1 of [1] (eq. 19-21). [1] uses equal leg masses
    (r = 1/6 sum r_i, eq. 15); here each leg is weighted by its URDF mass,
    plus the fixed body mass at the sphere centre.
    """
    raise NotImplementedError("shell rolling gait: step 5")


def gravity_torque(mass_center_x_mm, total_mass_kg):
    """Gravity torque about the contact point, [N m], eq. (22) of [1].

    tau_G = M g x_c, with x_c the horizontal distance from the contact point
    to the mass centre (ring_mass_center). Positive = tips the sphere forward
    onto the next sector. The sphere only rolls if this beats the resistance
    of the flat contact face (Gazebo: 1 N m did not tip the upright robot,
    2.5 N m did).
    """
    raise NotImplementedError("shell rolling gait: step 5")


# matrix flattening tool
def flatten(list_of_lists): return [el for sublist in list_of_lists for el in sublist]

if __name__ == "__main__":

    print("You can't run kinematic_laws.py directly! It's an internal utility library used by inverse_kinematic_server.py")
