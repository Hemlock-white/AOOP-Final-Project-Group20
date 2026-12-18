"""2D grid world for the walk / roll / morph decision.

Main types used by every other file:
    Terrain  IntEnum   SMOOTH, SLIPPERY, DRAGGY, BUMPY, OBSTACLE
    Mode     IntEnum   HEXAPOD, SHELL
    State    dataclass (x, y, mode, t)
    GridEnv  reset(grid, start, goal) -> obs ; step(action) -> obs, dt, done, info

Rules (proposal section 3.3)
    move one cell : dt = cell_size / speed[mode][terrain of target cell]
                    speed == 0 -> episode ends, info["fail"] = "blocked"
    morph         : dt = morph_time[to_shell | to_hexapod]
                    (optional) only when the 8 neighbours are not OBSTACLE
    success       : (x, y) == goal ; fail: blocked or t > t_max
Observation: 9x9 terrain patch centred on the robot (outside map = OBSTACLE),
             current mode, goal offset (dx, dy) in cells.
"""

from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

import numpy as np
import yaml

ACTIONS = ("up", "down", "left", "right", "morph")
MOVES = {0: (0, -1), 1: (0, 1), 2: (-1, 0), 3: (1, 0)}   # (dx, dy)
PATCH = 9


class Terrain(IntEnum):
    SMOOTH = 0
    SLIPPERY = 1
    DRAGGY = 2
    BUMPY = 3
    OBSTACLE = 4


class Mode(IntEnum):
    HEXAPOD = 0
    SHELL = 1


@dataclass
class State:
    x: int
    y: int
    mode: Mode
    t: float = 0.0


def load_speed_table(path=Path(__file__).with_name("speed_table.yaml")):
    """Return (cell_size, speed[Mode][Terrain] as np.ndarray (2, 5), morph_time dict)."""
    raise NotImplementedError


def step_cost(grid, state, action, table):
    """Seconds the action takes from `state`, or None if not allowed.

    Shared by GridEnv.step and expert.solve, so both always agree.
    """
    raise NotImplementedError


class GridEnv:
    def __init__(self, table=None, t_max=1800.0):
        self.table = table or load_speed_table()
        self.t_max = t_max

    def reset(self, grid, start, goal, mode=Mode.HEXAPOD):
        raise NotImplementedError

    def observe(self):
        """dict(patch=(9,9) int8, mode=int, goal=(2,) float32)."""
        raise NotImplementedError

    def step(self, action):
        """Return obs, dt, done, info (info: success / fail reason)."""
        raise NotImplementedError
