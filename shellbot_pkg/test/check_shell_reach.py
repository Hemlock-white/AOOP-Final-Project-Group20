#!/usr/bin/env python3
"""Offline kinematic check for the shell rolling gait. No ROS, no Gazebo.

Why
    The first rolling attempt asked a shell to bulge out of the closed
    sphere, and in Gazebo it moved the wrong way. Before sizing the new gait,
    this script asks the robot's own kinematic model which shell motions are
    possible and what they do to the support of the sphere.

Principle
    1. Reach. For each candidate target of a shell centre [x, y, phi, theta]
       solve the centre-mode IK exactly (Newton steps with the same Jacobian
       the CLIK of inverse_kinematic_server uses), then check the URDF joint
       limits on the motor angles and the Jacobian's conditioning.
    2. Effect. With the joint angles found, forward kinematics give where the
       shell centre, its tip (f_bottom) and its rim go. Compared with the
       closed sphere, that says how far the shell reaches past the ground:
         * tip (sphere upright on its flat face): the kick shell's tip must go
           below the flat face far enough that the sphere tilts past the
           opposite edge of the face, where gravity takes over;
         * roll (sphere on its side): the push shell's rim must reach past the
           current contact, behind the mass centre, so that the gravity torque
           (eq. 22 of Xu et al., ICIA 2018) turns the sphere forward.
    3. Tracking. The chosen trajectories are run through the IK node's
       discrete CLIK (q += J^-1 (0.3 xd_dot + k_vec e) DT, DT = 0.05 s) to
       check the tracking error and the largest joint step per tick.

    Gravity, contact forces, motor torques and shell collisions are not
    modelled: passing here is necessary, not sufficient. Gazebo decides.

Run from the repo root:
    python3 shellbot_pkg/test/check_shell_reach.py
"""
import os
import sys
from math import atan, atan2, cos, degrees, pi, sin

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from shellbot_pkg import shellbot_kinematic_laws as k  # noqa: E402

DT = 0.05                                   # inverse_kinematic_server.DT
K_VEC = np.array([6., 6., 6., 9.])          # inverse_kinematic_server.k_vec
FEED_FORWARD = 0.3                          # weight of xd_dot in the centre-mode CLIK


def closed_targets():
    return [np.array([0., 0., k.shell_heading(j), 2 * pi]) for j in range(6)]


def push_target(leg_j, radial, opening):
    """Closed centre moved `radial` mm along the shell heading, theta opened by `opening` rad."""
    h = k.shell_heading(leg_j)
    return np.array([radial * cos(h), radial * sin(h), h, 2 * pi - opening])


def reach(leg_j, target):
    """(q, ok, condition) for one target; q is None when there is no IK solution."""
    q = k.solve_center(leg_j, target)
    if q is None:
        return None, False, float('inf')
    jac = np.linalg.inv(k.centerj_jacob(leg_j + 1, q))
    return q, k.joint_limits_ok(q), float(np.linalg.cond(jac))


def flat_face():
    """(half-width a, floor z) of the flat face formed by the six closed tips."""
    tips = np.array([k.f_bottom(j + 1, *k.CLOSED_Q).ravel()[:3] for j in range(6)])
    return float(np.hypot(tips[:, 0], tips[:, 1]).mean()), float(tips[:, 2].min())


def check_tip(leg_j=k.ROLL_KICK_LEG):
    """Kick shell of phase "tip": how far it tilts the upright sphere."""
    a, floor = flat_face()
    closed = np.tile(k.CLOSED_Q, (6, 1))
    height = k.mass_center(closed)[2] - floor
    needed = atan(a / height)
    print('\n== tip: kick shell = leg %d (0-based), sphere upright ==' % leg_j)
    print('flat face half-width %.1f mm, mass centre %.1f mm above it -> tilt needed %.1f deg'
          % (a, height, degrees(needed)))
    print(' radial  opening | IK  limits  cond | tip below face  tip radius | tilt  margin')
    rows = []
    for opening in (0.0, 0.2, 0.4, 0.5, 0.6):
        for radial in (0., 10., 20., 30., 40.):
            q, ok, cond = reach(leg_j, push_target(leg_j, radial, opening))
            if q is None:
                print('  %5.0f  %6.2f  |  no' % (radial, opening))
                continue
            tip = k.f_bottom(leg_j + 1, *q).ravel()[:3]
            depth = floor - tip[2]
            tilt = atan(max(depth, 0.) / (np.hypot(tip[0], tip[1]) + a))
            rows.append((radial, opening, ok, tilt - needed))
            print('  %5.0f  %6.2f  | yes  %-5s %5.0f | %8.1f mm  %8.1f mm | %4.1f  %+5.1f deg'
                  % (radial, opening, ok, cond, depth, np.hypot(tip[0], tip[1]),
                     degrees(tilt), degrees(tilt - needed)))
    return rows


def check_roll(contact=2, direction=+1):
    """Push shell of phase "roll": torque on the sphere lying on its side.

    direction +1 = forward: the next contact is contact - 1, the push shell is
    contact + 1 (behind the motion), and forward turns the body positively
    about its z axis (the down direction seen in the body moves to smaller
    headings).
    """
    push = (contact + direction) % 6
    down = np.array([cos(k.shell_heading(contact)), sin(k.shell_heading(contact)), 0.])
    axis = np.array([0., 0., 1.]) * direction
    print('\n== roll: contact leg %d, push leg %d, direction %+d, sphere on its side ==' % (contact, push, direction))
    print(' radial  opening | IK  limits  cond | lift [mm] | torque [N m]')
    rows = []
    for opening in (0.0, 0.2):
        for radial in (0., 20., 30., 40., 50., 60.):
            q, ok, cond = reach(push, push_target(push, radial, opening))
            if q is None:
                print('  %5.0f  %6.2f  |  no' % (radial, opening))
                continue
            angles = np.tile(k.CLOSED_Q, (6, 1))
            angles[push] = q
            depth_c, point_c = k.side_support(contact, k.CLOSED_Q, down)
            depth_p, point_p = k.side_support(push, q, down)
            lift = depth_p - depth_c
            support = point_p if lift > 0 else point_c
            torque = k.gravity_torque(k.mass_center(angles), support, down, axis)
            rows.append((radial, opening, ok, lift, torque))
            print('  %5.0f  %6.2f  | yes  %-5s %5.0f | %8.1f  | %+7.3f'
                  % (radial, opening, ok, cond, lift, torque))
    return rows


def track(leg_j, goal, move_time, hold_time):
    """Run the IK node's discrete CLIK along closed -> goal -> closed with the smooth time law."""
    start = closed_targets()[leg_j]
    q = k.CLOSED_Q.copy()
    worst_error, worst_step, limits = 0., 0., True
    t, total = 0., 2 * move_time + hold_time
    while t <= total + 1e-9:
        if t < move_time:
            tau = t / move_time
            s, ds = (1 - cos(pi * tau)) / 2, pi / 2 * sin(pi * tau) / move_time
            x_d, xd_dot = start + (goal - start) * s, (goal - start) * ds
        elif t < move_time + hold_time:
            x_d, xd_dot = goal, np.zeros(4)
        else:
            tau = (t - move_time - hold_time) / move_time
            s, ds = (1 - cos(pi * tau)) / 2, pi / 2 * sin(pi * tau) / move_time
            x_d, xd_dot = goal + (start - goal) * s, (start - goal) * ds
        x = k.center_pose(leg_j, q)[[0, 1, 3, 4]]
        error = x_d - x
        q_dot = k.centerj_jacob(leg_j + 1, q).dot(FEED_FORWARD * xd_dot + K_VEC * error)
        q = q + q_dot * DT
        worst_error = max(worst_error, float(np.abs(error[:2]).max()))
        worst_step = max(worst_step, float(np.abs(q_dot * DT).max()))
        limits = limits and k.joint_limits_ok(q)
        t += DT
    print('  leg %d: largest xy error %.1f mm, largest joint step %.1f deg/tick, limits %s'
          % (leg_j, worst_error, degrees(worst_step), 'ok' if limits else 'EXCEEDED'))
    return worst_error, worst_step, limits


def main():
    print('closed joint angles (kinematic):', np.round(k.CLOSED_Q, 4),
          'limits', 'ok' if k.joint_limits_ok(k.CLOSED_Q) else 'EXCEEDED')
    print('mass centre (body frame, mm):', np.round(k.mass_center(np.tile(k.CLOSED_Q, (6, 1))), 1),
          '| sphere centre z %.1f mm' % k.center_pose(0, k.CLOSED_Q)[2])
    print('rolling direction (base_link yaw): %.1f deg' % degrees(k.roll_heading()))

    # the first attempt: 60 mm bulge with +0.8 rad tilt
    q, ok, _ = reach(0, np.array([60 * cos(k.shell_heading(0)), 60 * sin(k.shell_heading(0)),
                                  k.shell_heading(0), 2 * pi + 0.8]))
    print('first attempt (60 mm out, theta +0.8 rad): IK %s' % ('yes' if q is not None else 'no'))

    check_tip()
    check_roll()

    print('\n== CLIK tracking of the chosen trajectories (closed -> goal -> hold -> closed) ==')
    track(k.ROLL_KICK_LEG, push_target(k.ROLL_KICK_LEG, k.TIP_RADIAL, k.TIP_OPENING),
          k.TIP_PUSH_TIME, k.TIP_HOLD_TIME)
    track(3, push_target(3, k.PUSH_RADIAL, k.PUSH_OPENING), k.PUSH_TIME, k.ROLL_SETTLE_TIME)

if __name__ == '__main__':
    main()
