"""IL stage 1 expert: Dijkstra over (x, y, mode).

Why mode is part of the state: the same cell costs different time in each
mode, and switching costs morph_time. Without mode the search cannot weigh
"stop and morph now" against "keep walking".

solve(grid, start, goal, table, start_mode=HEXAPOD)
    -> actions list[int], states list[State], total_time float
Edge costs come from env.step_cost (the same function the environment uses),
so replaying the actions in GridEnv gives exactly total_time (test_expert.py).
"""

import heapq

from .env import Mode, State, step_cost


def solve(grid, start, goal, table, start_mode=Mode.HEXAPOD):
    raise NotImplementedError


def brute_force(grid, start, goal, table, max_len=12):
    """Exhaustive search for tiny maps; only used by tests."""
    raise NotImplementedError
