"""Surrogate kinematics of the hexapod gait under /cmd_vel, fitted to Gazebo.

Measured with shellbot_pkg/test/sim/cmd_probe.py (rl/measurements/cmd_probe.txt,
flat world, current repo robot: half-stall effort, p=100):

  command            steady body velocity        ratio
  vx 0.03/0.05/0.06  0.0250/0.0446/0.0566 m/s    0.83/0.89/0.94
  vx -0.05           -0.0448                     0.90
  vy 0.035/-0.05     0.0296/-0.0452              0.85/0.90
  wz 0.15/0.30/-0.22 0.144/0.288/-0.187 rad/s    0.96/0.96/0.85
  vx 0.05 + wz 0.15  0.0325 m/s, 0.107 rad/s     (trajectory_handler's joint scaling)
  1 s window std     0.001-0.005 m/s, 0.003-0.009 rad/s
  lag                0.35-0.45 s typical, up to 1.25 s (command latched at a phase start)
  after a stop       the current 1 s phase finishes: 0.3-5.6 cm, up to 9.6 deg

Model, reproducing trajectory_handler.on_move_update and the gait loop:
  * the command is normalised by (MAX_LINEAR_MPS, MAX_LINEAR_MPS, MAX_YAW_RAD_S) and
    scaled down when |(ux, uy)| + |uz| > 1;
  * it is latched at the start of each 1 s tripod phase (random phase offset), so a
    new command acts after 0-1 s and a stop lets the current phase finish;
  * the velocity over a phase is gain * latched command, gains drawn per episode from
    the measured range, plus per-phase noise.
Idealisations: flat ground, no slip on obstacles, the body is a disc of radius
ROBOT_RADIUS (feet at 0.27 m + stride), localisation is exact.
"""
import math
import numpy as np

MAX_LINEAR_MPS = 0.06          # 2 * 30 mm / 1 s (shellbot_kinematic_laws)
MAX_YAW_RAD_S = math.pi / 10   # 2 * pi/20 / 1 s
PHASE_TIME = 1.0               # GAIT_STEP_TIME
ROBOT_RADIUS = 0.30            # m, feet at 0.27 m from the centre plus stride

GAIN_LIN = (0.83, 0.95)
GAIN_YAW = (0.85, 0.97)
NOISE_LIN = 0.003              # m/s per phase (std)
NOISE_YAW = 0.006              # rad/s per phase (std)


def normalise_command(vx, vy, wz):
    """Same as trajectory_handler.on_move_update (in body axes)."""
    ux, uy, uz = vx / MAX_LINEAR_MPS, vy / MAX_LINEAR_MPS, wz / MAX_YAW_RAD_S
    scale = max(1.0, math.hypot(ux, uy) + abs(uz))
    return ux / scale, uy / scale, uz / scale


class HexapodSurrogate(object):
    """Planar pose (x, y, yaw) driven by cmd_vel through the latched-phase gait model."""

    def __init__(self, rng=None, randomise=True):
        self.rng = rng if rng is not None else np.random.default_rng()
        self.randomise = randomise
        self.reset(0.0, 0.0, 0.0)

    def reset(self, x, y, yaw):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        r = self.rng
        if self.randomise:
            self.gain = np.array([r.uniform(*GAIN_LIN), r.uniform(*GAIN_LIN), r.uniform(*GAIN_YAW)])
            self.phase_t = r.uniform(0.0, PHASE_TIME)   # time left in the current phase
        else:
            self.gain = np.array([0.9, 0.88, 0.93])
            self.phase_t = 0.0
        self.cmd = np.zeros(3)       # most recent command (normalised)
        self.latched = np.zeros(3)   # command of the current phase
        self.vel = np.zeros(3)       # body velocity of the current phase
        self.moving = False

    def command(self, vx, vy, wz):
        self.cmd = np.array(normalise_command(vx, vy, wz))

    def _new_phase(self):
        self.latched = self.cmd.copy()
        self.moving = bool(np.any(self.latched != 0))
        if self.moving:
            v = self.gain * self.latched * np.array([MAX_LINEAR_MPS, MAX_LINEAR_MPS, MAX_YAW_RAD_S])
            if self.randomise:
                v = v + self.rng.normal(0.0, 1.0, 3) * np.array([NOISE_LIN, NOISE_LIN, NOISE_YAW])
            self.vel = v
        else:
            self.vel = np.zeros(3)
        self.phase_t = PHASE_TIME

    def step(self, dt):
        """Advance dt seconds; returns the pose."""
        if self.phase_t <= 0.0:
            # robot at rest starts a phase as soon as a command arrives
            if np.any(self.cmd != 0):
                self._new_phase()
            else:
                self.vel = np.zeros(3)
                return self.x, self.y, self.yaw
        h = min(dt, self.phase_t)
        self._integrate(h)
        self.phase_t -= h
        if dt - h > 1e-9:
            if np.any(self.cmd != 0) or self.moving:
                self._new_phase()
                if not self.moving:
                    self.phase_t = 0.0
            self.step(dt - h)
        return self.x, self.y, self.yaw

    def _integrate(self, h):
        vx, vy, wz = self.vel
        ym = self.yaw + 0.5 * wz * h
        c, s = math.cos(ym), math.sin(ym)
        self.x += (c * vx - s * vy) * h
        self.y += (s * vx + c * vy) * h
        self.yaw = (self.yaw + wz * h + math.pi) % (2 * math.pi) - math.pi
