"""Layer 1 checks: is the expert optimal and replayable?"""
import numpy as np
import pytest

from ml.env import DEFAULT_FAIL_PENALTY, KnownMapEnv, Terrain
from ml.expert import Expert, brute_force, dijkstra_forward, solve
from ml.styles import SpeedTable
from ml.terrain import DEFAULT_PARAMS, hand_made_cases, make_map

TABLE = SpeedTable.load()


@pytest.mark.parametrize("seed", range(6))
def test_dijkstra_equals_brute_force_on_tiny_maps(seed):
    rng = np.random.default_rng(seed)
    g = rng.integers(0, 6, size=(3, 4)).astype(np.int8)
    g[rng.random((3, 4)) < 0.15] = Terrain.OBSTACLE
    g[0, 0] = g[2, 3] = Terrain.SMOOTH
    start, goal = (0, 0), (3, 2)
    bf = brute_force(g, start, goal, TABLE, max_len=6)
    fw = dijkstra_forward(g, start, goal, TABLE)
    _, _, _, cost = solve(g, start, goal, TABLE) if np.isfinite(fw) else (0, 0, 0, np.inf)
    assert fw == pytest.approx(bf)
    assert cost == pytest.approx(fw)


@pytest.mark.parametrize("seed", range(3))
def test_cost_to_go_equals_forward_dijkstra_on_random_maps(seed):
    rng = np.random.default_rng(100 + seed)
    p = dict(DEFAULT_PARAMS, size=12, min_dist=6)
    g, s, goal, _ = make_map(rng, p)
    ex = Expert(g, goal, TABLE)
    assert ex.value(*s, 1) == pytest.approx(dijkstra_forward(g, s, goal, TABLE))


def test_replay_time_equals_planned_cost():
    rng = np.random.default_rng(7)
    g, s, goal, _ = make_map(rng)
    actions, cells, styles, cost = solve(g, s, goal, TABLE)
    env = KnownMapEnv(TABLE, fail_mode="penalty", fail_penalty=0.0)
    env.reset(g, s, goal)
    hz_sum = 0.0
    for a in actions:
        _, _, done, info = env.step(a)
        hz_sum += info["hazard"]
    assert done and (env.x, env.y) == goal
    assert env.t + DEFAULT_FAIL_PENALTY * hz_sum == pytest.approx(cost)


def _plan(case):
    a, cells, styles, _ = solve(case["grid"], case["start"], case["goal"], TABLE)
    return cells, styles


def test_hand_made_rough_band():
    case = hand_made_cases()[0]
    cells, styles = _plan(case)
    g = case["grid"]
    on_rough = [st for (x, y), st in zip(cells, styles) if g[y, x] == Terrain.ROUGH]
    assert on_rough and set(on_rough) == {3}                       # careful
    far = [st for (x, y), st in zip(cells, styles) if x < 7 or x > 16]
    assert set(far[1:]) == {0}                                     # fast


def test_hand_made_slippery_detour():
    case = hand_made_cases()[1]
    cells, styles = _plan(case)
    g = case["grid"]
    assert all(g[y, x] != Terrain.SLIPPERY for x, y in cells)


def test_hand_made_mixed_bands_switches_styles():
    case = hand_made_cases()[2]
    cells, styles = _plan(case)
    assert len(set(styles)) >= 3
    g = case["grid"]
    assert {st for (x, y), st in zip(cells, styles) if g[y, x] == Terrain.ROUGH} == {3}
