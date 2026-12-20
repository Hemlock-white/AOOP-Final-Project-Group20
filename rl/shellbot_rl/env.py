"""Gymnasium environments: the hexapod navigating to a goal on a 2D occupancy map.

Class hierarchy (AOOP):
  ShellNavEnv            abstract: surrogate robot, LiDAR, reward, termination
    KnownMapNavEnv       always the packaged nav_pkg map (the Gazebo world new_world)
    RandomMapNavEnv      a new random room with obstacles every episode
    MixedMapNavEnv       packaged map with probability p_known, otherwise random

The policy itself never sees the map: it gets 36 LiDAR sectors, the goal in the robot
frame and its previous action (obs.py). "Known map" only means which world it trains in.
"""
import math
import numpy as np
import gymnasium as gym
from gymnasium import spaces

from . import obs as O
from .maps import OccupancyMap, RandomMapGenerator
from .robot import HexapodSurrogate, ROBOT_RADIUS


class RewardConfig(object):
    progress = 10.0       # per metre of distance to goal reduced
    time = 0.01           # per control step
    collision = 10.0
    goal = 10.0
    near = 0.05           # per step while clearance < near_margin
    near_margin = 0.12    # m beyond the robot radius


class ShellNavEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, control_dt=0.5, substeps=5, max_steps=800, goal_tol=0.25,
                 goal_dist=(1.0, 6.0), randomise=True, seed=None, reward=None):
        super().__init__()
        self.control_dt = control_dt
        self.substeps = substeps
        self.max_steps = max_steps
        self.goal_tol = goal_tol
        self.goal_dist = goal_dist
        self.randomise = randomise
        self.rw = reward or RewardConfig()
        self.rng = np.random.default_rng(seed)
        self.robot = HexapodSurrogate(self.rng, randomise=randomise)
        self.angles = O.beam_angles()
        self.observation_space = spaces.Box(-1.0, 1.0, shape=(O.OBS_DIM,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(O.ACT_DIM,), dtype=np.float32)
        self.map = None
        self.goal = (0.0, 0.0)
        self.fixed_task = None

    # ---------- to be specialised ----------
    def _next_map(self):
        raise NotImplementedError

    # ---------- helpers ----------
    def set_task(self, start, goal):
        """Fix start (x, y, yaw) and goal (x, y) for the following resets (evaluation)."""
        self.fixed_task = (tuple(start), tuple(goal))

    def _sample_task(self):
        free = self.map.free_cells(ROBOT_RADIUS + 0.1)
        if len(free) < 2:
            return None
        for _ in range(50):
            s = free[self.rng.integers(len(free))]
            g = free[self.rng.integers(len(free))]
            d = math.hypot(*(g - s))
            if self.goal_dist[0] <= d <= self.goal_dist[1] and \
                    self.map.reachable(s, g, ROBOT_RADIUS + 0.02):
                return (s[0], s[1], self.rng.uniform(-math.pi, math.pi)), (g[0], g[1])
        return None

    def scan(self):
        x, y, yaw = self.robot.x, self.robot.y, self.robot.yaw
        r = self.map.raycast(x, y, self.angles + yaw, O.RANGE_MAX)
        if self.randomise:
            r = r + self.rng.normal(0.0, O.LIDAR_NOISE, r.shape)
        return r

    def _obs(self):
        gb = O.goal_in_body(self.robot.x, self.robot.y, self.robot.yaw, *self.goal)
        return O.build_obs(self.scan(), gb, self.prev_action)

    def goal_distance(self):
        return math.hypot(self.goal[0] - self.robot.x, self.goal[1] - self.robot.y)

    # ---------- gym API ----------
    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
            self.robot.rng = self.rng
        task = None
        while task is None:
            if self.fixed_task is None or self.map is None:
                self.map = self._next_map()
            task = self.fixed_task or self._sample_task()
        start, self.goal = task
        self.robot.reset(*start)
        self.prev_action = np.zeros(O.ACT_DIM)
        self.steps = 0
        self.path_len = 0.0
        self.min_clearance = float('inf')
        return self._obs(), {}

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.robot.command(*O.action_to_cmd(action))
        d0 = self.goal_distance()
        collided = False
        h = self.control_dt / self.substeps
        for _ in range(self.substeps):
            px, py = self.robot.x, self.robot.y
            self.robot.step(h)
            self.path_len += math.hypot(self.robot.x - px, self.robot.y - py)
            c = self.map.clearance(self.robot.x, self.robot.y)
            self.min_clearance = min(self.min_clearance, c)
            if c < ROBOT_RADIUS:
                collided = True
                break
        d1 = self.goal_distance()
        self.steps += 1
        rw = self.rw
        reward = rw.progress * (d0 - d1) - rw.time
        if self.map.clearance(self.robot.x, self.robot.y) < ROBOT_RADIUS + rw.near_margin:
            reward -= rw.near
        reached = d1 < self.goal_tol
        terminated = collided or reached
        if collided:
            reward -= rw.collision
        if reached:
            reward += rw.goal
        truncated = self.steps >= self.max_steps and not terminated
        self.prev_action = action
        info = {'collision': collided, 'success': reached, 'path_len': self.path_len,
                'time': self.steps * self.control_dt, 'min_clearance': self.min_clearance}
        return self._obs(), float(reward), terminated, truncated, info


class KnownMapNavEnv(ShellNavEnv):
    def __init__(self, **kw):
        super().__init__(**kw)
        self._map = OccupancyMap.packaged()

    def _next_map(self):
        return self._map


class RandomMapNavEnv(ShellNavEnv):
    def __init__(self, generator=None, **kw):
        super().__init__(**kw)
        self.gen = generator or RandomMapGenerator()

    def _next_map(self):
        return self.gen.sample(self.rng)


class MixedMapNavEnv(ShellNavEnv):
    def __init__(self, p_known=0.3, generator=None, **kw):
        super().__init__(**kw)
        self.p_known = p_known
        self._known = OccupancyMap.packaged()
        self.gen = generator or RandomMapGenerator()

    def _next_map(self):
        return self._known if self.rng.random() < self.p_known else self.gen.sample(self.rng)


ENVS = {'known': KnownMapNavEnv, 'random': RandomMapNavEnv, 'mixed': MixedMapNavEnv}


def make_env(kind='mixed', **kw):
    return ENVS[kind](**kw)
