"""2D grid world: hexapod navigation with a gait style per move.

Main types used by every other file
    Terrain   IntEnum  SMOOTH, BUMPY, ROUGH, SLIPPERY, SOFT, SLOPE, OBSTACLE (true map codes)
    Belief codes       the terrain codes plus UNKNOWN (never seen) and FREE (seen free, terrain unknown)
    GridNavEnv (abstract) -> KnownMapEnv (stage 1), UnknownMapEnv (stage 2)

Grid convention: grid[y, x], x to the right, y down; cell = table.cell_size metres.

Action = direction * n_styles + style, direction in DIRS (8 neighbours, 0 = +x, then
clockwise on screen). One move:
    dt     = switch_time [if style changes] + (L/2) / v[style][terrain(from)] + (L/2) / v[style][terrain(to)]
    hazard = (L/2) * lambda[style][terrain(from)] + (L/2) * lambda[style][terrain(to)]
    L = cell_size (straight) or sqrt(2) * cell_size (diagonal), lambda = -ln(1 - fail_rate)
A diagonal move needs both side cells free (no corner cutting). A move into an obstacle,
outside the map or onto a terrain the style cannot cross is "blocked": the robot stays and
loses BLOCKED_TIME. After each move a fall/stuck event is drawn with P = 1 - exp(-hazard);
with fail_mode "end" (default) the event ends the episode as a failure, with "penalty" it
adds fail_penalty seconds and the robot goes on.
"""

from abc import ABC, abstractmethod
from enum import IntEnum

import numpy as np

from .styles import SpeedTable


class Terrain(IntEnum):
    SMOOTH = 0
    BUMPY = 1
    ROUGH = 2
    SLIPPERY = 3
    SOFT = 4
    SLOPE = 5
    OBSTACLE = 6


N_TERRAIN = 6                    # traversable classes
OBSTACLE = int(Terrain.OBSTACLE)
UNKNOWN = 7                      # belief: never seen
FREE = 8                         # belief: seen by the LiDAR as free, terrain class unknown
N_CODES = 9

DIRS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
N_DIRS = len(DIRS)
PATCH = 11                       # observation patch side (cells), robot in the centre
BLOCKED_TIME = 1.0               # s lost by a blocked move
DEFAULT_FAIL_PENALTY = 600.0     # s, K in the expert cost time + K * hazard (see notes: a fall ends the mission)


def encode(direction, style, n_styles):
    return int(direction) * n_styles + int(style)


def decode(action, n_styles):
    return divmod(int(action), n_styles)


def step_length(direction, cell_size):
    dx, dy = DIRS[direction]
    return cell_size * (np.sqrt(2.0) if dx and dy else 1.0)


def move_target(grid, x, y, direction):
    """Target cell of a move, or None if it leaves the map, hits an obstacle or cuts a corner.
    `grid` may be a true map or a belief (unknown cells count as free)."""
    h, w = grid.shape
    dx, dy = DIRS[direction]
    nx, ny = x + dx, y + dy
    if not (0 <= nx < w and 0 <= ny < h) or grid[ny, nx] == OBSTACLE:
        return None
    if dx and dy and (grid[y, nx] == OBSTACLE or grid[ny, x] == OBSTACLE):
        return None
    return nx, ny


def move_cost(grid, x, y, style_prev, action, table):
    """(dt, hazard, (nx, ny)) of `action` from (x, y) on the true map `grid`, or None if blocked.

    The expert's vectorised graph (graph.py) uses the same formula; tests check they agree.
    """
    direction, style = decode(action, table.n_styles)
    tgt = move_target(grid, x, y, direction)
    if tgt is None:
        return None
    nx, ny = tgt
    st = table.styles[style]
    a, b = int(grid[y, x]), int(grid[ny, nx])
    if not (st.traversable(a) and st.traversable(b)):
        return None
    half = 0.5 * step_length(direction, table.cell_size)
    dt = st.time(a, half) + st.time(b, half)
    if style != style_prev:
        dt += table.switch_time
    hz = st.hazard(a, half) + st.hazard(b, half)
    return dt, hz, (nx, ny)


def extract_patch(arr, x, y, size=PATCH, fill=OBSTACLE):
    r = size // 2
    h, w = arr.shape
    out = np.full((size, size), fill, dtype=arr.dtype)
    x0, x1 = max(0, x - r), min(w, x + r + 1)
    y0, y1 = max(0, y - r), min(h, y + r + 1)
    out[y0 - (y - r):y1 - (y - r), x0 - (x - r):x1 - (x - r)] = arr[y0:y1, x0:x1]
    return out


def distance_field(belief, goal):
    """Geometric 8-connected distance (cells) to the goal over non-obstacle cells of
    `belief` (unknown counts as free); inf where unreachable. Used as an observation
    feature: on a known map it is the obstacle-aware 'which way is the goal' hint, on an
    unknown map it is the optimistic version a real robot would compute. It knows nothing
    about terrain classes or styles: those are what the policy has to learn."""
    from .graph import grid_distance
    return grid_distance(belief != OBSTACLE, goal)


class GridNavEnv(ABC):
    """Base environment. Subclasses decide what the robot knows (the belief map)."""

    def __init__(self, table=None, fail_penalty=DEFAULT_FAIL_PENALTY, max_steps=None,
                 fail_mode="end", draw_falls=True):
        self.table = table or SpeedTable.load()
        self.draw_falls = draw_falls     # False: no fall events (demonstration videos)
        self.fail_penalty = fail_penalty
        self.max_steps = max_steps
        if fail_mode not in ("end", "penalty"):
            raise ValueError(fail_mode)
        self.fail_mode = fail_mode

    # --- episode ---------------------------------------------------------------------------
    def reset(self, grid, start, goal, style=1, seed=0):
        self.grid = np.asarray(grid, dtype=np.int8)
        self.h, self.w = self.grid.shape
        self.x, self.y = (int(start[0]), int(start[1]))
        self.goal = (int(goal[0]), int(goal[1]))
        self.style = int(style)
        self.t = 0.0
        self.steps = 0
        self.n_switch = 0
        self.n_blocked = 0
        self.done = False
        self.rng = np.random.default_rng(seed)               # fall / stuck draws
        self.sense_rng = np.random.default_rng([seed, 1])    # sensor noise, own stream so all
        # methods see the same fall draws for the same seed (common random numbers)
        self._max_steps = self.max_steps or 6 * (self.h + self.w)
        self.belief = self._initial_belief()
        self._dist = None
        self._sense()
        return self.observe()

    def step(self, action):
        assert not self.done, "episode is over"
        info = {}
        mc = move_cost(self.grid, self.x, self.y, self.style, action, self.table)
        self.steps += 1
        if mc is None:
            self.t += BLOCKED_TIME
            self.n_blocked += 1
            info["blocked"] = True
            dt = BLOCKED_TIME
        else:
            dt, hz, (self.x, self.y) = mc
            new_style = decode(action, self.table.n_styles)[1]
            self.n_switch += int(new_style != self.style)
            self.style = new_style
            self.t += dt
            info["hazard"] = hz
            if self.rng.random() < -np.expm1(-hz) and self.draw_falls:
                if self.fail_mode == "end":
                    self.done = True
                    info["fail"] = "fall"
                else:
                    self.t += self.fail_penalty
                    dt += self.fail_penalty
                    info["fall"] = True
            self._sense()
        if not self.done and (self.x, self.y) == self.goal:
            self.done = True
            info["success"] = True
        elif not self.done and self.steps >= self._max_steps:
            self.done = True
            info["fail"] = "timeout"
        return self.observe(), dt, self.done, info

    # --- what the robot knows --------------------------------------------------------------
    @abstractmethod
    def _initial_belief(self):
        """Belief map at reset (int8 codes, same shape as the grid)."""

    def _sense(self):
        """Update self.belief after a move. Default: nothing to learn."""

    def dist_field(self):
        if self._dist is None:
            self._dist = distance_field(self.belief, self.goal)
        return self._dist

    def observe(self):
        """dict(patch (P,P) int8 belief codes, dist (P,P) float32 distance-to-goal relative to
        the robot's cell [cells, clipped to +-P, unreachable = +P], style int, goal (2,) float32
        offset in cells, pos (2,) int)."""
        d = self.dist_field()
        with np.errstate(invalid="ignore"):   # inf - inf when the goal is cut off in the belief
            rel = extract_patch(d, self.x, self.y, fill=np.inf) - d[self.y, self.x]
        rel = np.clip(np.nan_to_num(rel, nan=PATCH, posinf=PATCH), -PATCH, PATCH)
        return dict(patch=extract_patch(self.belief, self.x, self.y),
                    dist=rel.astype(np.float32),
                    style=self.style,
                    goal=np.array([self.goal[0] - self.x, self.goal[1] - self.y], np.float32),
                    pos=np.array([self.x, self.y]))


class KnownMapEnv(GridNavEnv):
    """Stage 1: the robot knows the true map."""

    def _initial_belief(self):
        return self.grid.copy()


def _ray_cells(dx, dy):
    """Cells strictly between (0,0) and (dx,dy) on a straight digital line."""
    n = max(abs(dx), abs(dy))
    return [(int(round(i * dx / n)), int(round(i * dy / n))) for i in range(1, n)]


class UnknownMapEnv(GridNavEnv):
    """Stage 2: the map is discovered while moving.

    Obstacles: seen within `lidar_radius` cells with line of sight (2D occlusion).
    Terrain class: read within `terrain_radius` cells (Chebyshev), wrong with probability
    `misclass` (then a random other class); the last reading is kept. Seen-but-far free
    cells are FREE, never-seen cells UNKNOWN.
    """

    def __init__(self, *args, lidar_radius=8, terrain_radius=1, misclass=0.1, **kw):
        super().__init__(*args, **kw)
        self.lidar_radius = lidar_radius
        self.terrain_radius = terrain_radius
        self.misclass = misclass
        r = lidar_radius
        self._rays = [(dx, dy, _ray_cells(dx, dy))
                      for dy in range(-r, r + 1) for dx in range(-r, r + 1)
                      if dx * dx + dy * dy <= r * r]

    def _initial_belief(self):
        return np.full(self.grid.shape, UNKNOWN, dtype=np.int8)

    def _sense(self):
        g, b, x0, y0 = self.grid, self.belief, self.x, self.y
        new_obstacle = False
        for dx, dy, ray in self._rays:
            x, y = x0 + dx, y0 + dy
            if not (0 <= x < self.w and 0 <= y < self.h):
                continue
            if any(g[y0 + cy, x0 + cx] == OBSTACLE for cx, cy in ray):
                continue   # ray cells lie between two in-map cells, so they are in the map
            if g[y, x] == OBSTACLE:
                if b[y, x] != OBSTACLE:
                    b[y, x] = OBSTACLE
                    new_obstacle = True
            elif b[y, x] == UNKNOWN:
                b[y, x] = FREE
        r = self.terrain_radius
        for y in range(max(0, y0 - r), min(self.h, y0 + r + 1)):
            for x in range(max(0, x0 - r), min(self.w, x0 + r + 1)):
                t = int(g[y, x])
                if t == OBSTACLE:
                    continue
                if self.misclass and self.sense_rng.random() < self.misclass:
                    t = int(self.sense_rng.choice([k for k in range(N_TERRAIN) if k != t]))
                b[y, x] = t
        if new_obstacle:
            self._dist = None
