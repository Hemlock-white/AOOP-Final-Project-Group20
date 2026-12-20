"""Observation and action conventions shared by the surrogate env and the ROS node.

Pure numpy, Python 3.8 compatible.

LiDAR (shellbot_pkg/models/sensors.urdf.xacro): 360 beams, angle -pi..pi (1 deg),
range 0.10-5.0 m, gaussian noise 0.01 m, 10 Hz, frame lidar_link (= base_link yaw).
"""
import math
import numpy as np

N_BEAMS = 360
ANGLE_MIN = -math.pi
ANGLE_INC = 2 * math.pi / N_BEAMS
RANGE_MIN = 0.10
RANGE_MAX = 5.0
LIDAR_NOISE = 0.01

N_SECTORS = 36            # min-pooled sectors of 10 deg
OBS_RANGE = 3.0           # ranges clipped here before normalising (far walls carry little information)
GOAL_DIST_SCALE = 5.0

ACT_DIM = 3               # vx, vy, wz in [-1, 1]
VX_MAX = 0.06
VY_MAX = 0.06
WZ_MAX = math.pi / 10

OBS_DIM = N_SECTORS + 4 + ACT_DIM


def beam_angles():
    return ANGLE_MIN + ANGLE_INC * np.arange(N_BEAMS)


def clean_ranges(ranges):
    """NaN, inf and out-of-limit returns -> RANGE_MAX (Gazebo reports inf for no hit)."""
    r = np.asarray(ranges, dtype=np.float64).copy()
    bad = ~np.isfinite(r) | (r < RANGE_MIN) | (r > RANGE_MAX)
    r[bad] = RANGE_MAX
    return r


def pool_sectors(ranges, angles=None):
    """Beams -> N_SECTORS minima by angle. Sector k covers [-pi + k*w, -pi + (k+1)*w), w = 2 pi / N_SECTORS.

    angles default to the surrogate's beams; the ROS node passes the LaserScan's own angles
    (Gazebo spreads 360 samples over [-pi, pi] inclusive).
    """
    r = clean_ranges(ranges)
    a = beam_angles() if angles is None else np.asarray(angles, dtype=np.float64)
    w = 2 * math.pi / N_SECTORS
    k = np.floor(((a + math.pi) % (2 * math.pi)) / w).astype(int) % N_SECTORS
    out = np.full(N_SECTORS, RANGE_MAX)
    np.minimum.at(out, k, r)
    return out


def build_obs(ranges, goal_body, prev_action, angles=None):
    """ranges: LiDAR ranges (angles: their beam angles in the robot frame, default the 360-beam layout);
    goal_body: goal (x, y) in the robot frame; prev_action in [-1, 1]^3."""
    sec = np.minimum(pool_sectors(ranges, angles), OBS_RANGE) / OBS_RANGE
    gx, gy = float(goal_body[0]), float(goal_body[1])
    d = math.hypot(gx, gy)
    ang = math.atan2(gy, gx)
    goal = np.array([min(d, GOAL_DIST_SCALE) / GOAL_DIST_SCALE, math.cos(ang), math.sin(ang),
                     1.0 if d < 0.6 else 0.0])
    return np.concatenate([sec, goal, np.clip(prev_action, -1, 1)]).astype(np.float32)


def action_to_cmd(action):
    """Policy action in [-1, 1]^3 -> (vx, vy, wz) for /cmd_vel."""
    a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
    return float(a[0] * VX_MAX), float(a[1] * VY_MAX), float(a[2] * WZ_MAX)


def goal_in_body(x, y, yaw, gx, gy):
    dx, dy = gx - x, gy - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy
