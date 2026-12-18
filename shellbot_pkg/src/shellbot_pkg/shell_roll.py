#!/usr/bin/env python3
"""Shell-mode rolling: pure functions, no ROS.

Where it sits
    trajectory_handler.py (main loop, mode == "shell") imports this module
    and calls `roll_step()` once per tick (DT = 0.05 s). The returned
    6 x 4 shell-centre targets go out on /des_feet_position exactly like the
    existing closure step 4, so inverse_kinematic_server.py (CLIK index 1)
    turns them into joint angles without any change.

Idea
    The closed robot is a sphere of radius `kinematic_laws.radius` (165 mm).
    To roll forward, the shells nearest the ground push outward/backward in
    turn. That moves the contact point behind the centre of mass, gravity
    makes a torque, and the sphere tips forward. One push per 60 deg of
    rotation, because the six shells are spaced pi/3 apart.

Data in / out (all angles in rad, lengths in mm, like trajectory_handler)
    in : command   (forward speed fraction in [-1, 1], from /cmd_vel)
         roll_angle (how far the shell has turned, from /imu via imu_monitor)
         phase      (0..1 inside the current push, kept by the caller)
    out: targets   6 x 4 array [x, y, phi, theta] for the six shell centres

Keep this file pure (numpy only) so tests/test_shell_roll.py can run
without ROS or Gazebo.
"""

from math import pi

import numpy as np

try:
    import shellbot_kinematic_laws as kinematic_laws
except ImportError:
    from shellbot_pkg import shellbot_kinematic_laws as kinematic_laws

# ---------------------------------------------------------------- parameters
PUSH_TIME = 0.6          # [s]   duration of one shell push (tune in Gazebo)
PUSH_DEPTH = 25.0        # [mm]  how far a pushing shell moves outward
PUSH_TILT = 0.35         # [rad] extra theta while pushing
SECTOR = pi / 3          # [rad] rotation covered by one push (6 shells)
STOP_RATE = 0.05         # [rad/s] below this IMU roll rate we call it stopped


def closed_targets():
    """6 x 4 shell-centre pose of the closed sphere (same as closed_center)."""
    # TODO: reuse trajectory_handler.closed_center logic, 0-based legs
    raise NotImplementedError


def ground_leg(roll_angle):
    """Index (0..5) of the shell currently closest to the ground.

    roll_angle: accumulated rotation about the rolling axis [rad].
    Hint: int(round(roll_angle / SECTOR)) % 6, then fix the offset once
    by watching Gazebo.
    """
    raise NotImplementedError


def push_offset(phase):
    """Extra [dx, dy, dphi, dtheta] for the pushing shell at phase 0..1.

    Use trajectory_handler.smooth() style: zero speed at start and end,
    maximum push at phase = 0.5.
    """
    raise NotImplementedError


def roll_step(command, roll_angle, phase):
    """One tick of the rolling gait.

    Returns (targets 6x4, velocities 6x4, next_phase).
    command == 0  -> hold closed_targets() (brake).
    command  > 0  -> push with ground_leg(roll_angle) (and its neighbour).
    command  < 0  -> mirror: push the other side.
    """
    raise NotImplementedError


def is_stopped(roll_rate):
    """True when the IMU roll rate says the sphere has come to rest."""
    return abs(roll_rate) < STOP_RATE
