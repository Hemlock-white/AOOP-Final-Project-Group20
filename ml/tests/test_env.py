"""Layer 1 checks: is the simulator right?"""
import numpy as np
import pytest

from ml.env import (FREE, OBSTACLE, UNKNOWN, KnownMapEnv, Terrain, UnknownMapEnv, encode,
                    move_cost)
from ml.styles import SpeedTable

TABLE = SpeedTable.load()
S = TABLE.n_styles
FAST, NORMAL, STEADY, CAREFUL = 0, 1, 2, 3
RIGHT, DOWN_RIGHT = 0, 1


def smooth(h=3, w=3):
    return np.zeros((h, w), np.int8)


def test_table_matches_shared_format():
    assert [s.name for s in TABLE.styles] == ["fast", "normal", "steady", "careful"]
    assert TABLE.cell_size == 0.25 and TABLE.switch_time == 2.0
    assert TABLE.status() in ("assumed", "mixed", "measured")


def test_move_time_matches_hand_calculation():
    env = KnownMapEnv(TABLE)
    env.reset(smooth(), (0, 1), (2, 1), style=NORMAL)
    _, dt, done, info = env.step(encode(RIGHT, NORMAL, S))
    assert dt == pytest.approx(0.25 / TABLE.styles[NORMAL].speed[0])
    assert not done and env.n_switch == 0


def test_half_cell_rule_and_switch_time():
    g = smooth()
    g[1, 1] = Terrain.ROUGH
    dt, hz, tgt = move_cost(g, 0, 1, NORMAL, encode(RIGHT, CAREFUL, S), TABLE)
    st = TABLE.styles[CAREFUL]
    assert tgt == (1, 1)
    assert dt == pytest.approx(2.0 + 0.125 / st.speed[0] + 0.125 / st.speed[2])
    assert hz == pytest.approx(0.125 * (st.hazard_per_m(0) + st.hazard_per_m(2)))


def test_diagonal_length_and_no_corner_cutting():
    g = smooth()
    dt, _, _ = move_cost(g, 0, 0, FAST, encode(DOWN_RIGHT, FAST, S), TABLE)
    assert dt == pytest.approx(np.sqrt(2) * 0.25 / TABLE.styles[FAST].speed[0])
    g[0, 1] = OBSTACLE
    assert move_cost(g, 0, 0, FAST, encode(DOWN_RIGHT, FAST, S), TABLE) is None


def test_nobody_enters_obstacle_or_leaves_map():
    g = smooth()
    g[1, 1] = OBSTACLE
    env = KnownMapEnv(TABLE)
    env.reset(g, (0, 1), (2, 2))
    for s in range(S):
        _, dt, _, info = env.step(encode(RIGHT, s, S))
        assert info.get("blocked") and env.x == 0
    assert move_cost(g, 2, 2, NORMAL, encode(RIGHT, NORMAL, S), TABLE) is None


def test_fall_frequency_matches_fail_rate():
    # fast on rough: P(fail over 1 cell) = 1 - (1 - f)^0.25
    g = np.full((1, 2), Terrain.ROUGH, np.int8)
    f = TABLE.styles[FAST].fail_rate[2]
    p = 1 - (1 - f) ** 0.25
    env = KnownMapEnv(TABLE)
    falls = 0
    n = 4000
    for seed in range(n):
        env.reset(g, (0, 0), (1, 0), style=FAST, seed=seed)
        _, _, _, info = env.step(encode(RIGHT, FAST, S))
        falls += info.get("fail") == "fall"
    assert abs(falls / n - p) < 4 * np.sqrt(p * (1 - p) / n)


def test_penalty_mode_continues():
    g = np.full((1, 3), Terrain.ROUGH, np.int8)
    env = KnownMapEnv(TABLE, fail_mode="penalty")
    for seed in range(200):
        env.reset(g, (0, 0), (2, 0), style=FAST, seed=seed)
        _, dt, done, info = env.step(encode(RIGHT, FAST, S))
        if info.get("fall"):
            assert not done and dt > env.fail_penalty
            return
    pytest.fail("no fall drawn")


def test_success_and_timeout():
    env = KnownMapEnv(TABLE, max_steps=3)
    env.reset(smooth(1, 2), (0, 0), (1, 0))
    _, _, done, info = env.step(encode(RIGHT, NORMAL, S))
    assert done and info["success"]
    env.reset(smooth(1, 5), (0, 0), (4, 0))
    for _ in range(3):
        _, _, done, info = env.step(encode(4, NORMAL, S))   # left: blocked
    assert done and info["fail"] == "timeout"


def test_observation_shapes_and_dist_hint():
    env = KnownMapEnv(TABLE)
    obs = env.reset(smooth(5, 5), (0, 2), (4, 2))
    assert obs["patch"].shape == (11, 11) and obs["dist"].shape == (11, 11)
    assert obs["patch"][5, 4] == OBSTACLE          # outside the map
    assert obs["dist"][5, 6] == pytest.approx(-1)  # one step closer to the goal
    assert list(obs["goal"]) == [4, 0]


def test_unknown_env_lidar_radius_and_occlusion():
    g = smooth(1, 20)
    g[0, 5] = OBSTACLE
    env = UnknownMapEnv(TABLE, misclass=0.0)
    env.reset(g, (0, 0), (19, 0))
    b = env.belief
    assert b[0, 5] == OBSTACLE                    # seen
    assert (b[0, 6:] == UNKNOWN).all()            # hidden behind it
    assert (b[0, 2:5] == FREE).all()              # seen free, class unknown
    assert b[0, 1] == Terrain.SMOOTH              # within the terrain radius
    g2 = smooth(1, 20)
    env.reset(g2, (0, 0), (19, 0))
    assert env.belief[0, 8] == FREE and env.belief[0, 9] == UNKNOWN   # radius 8


def test_unknown_env_misclassification_rate():
    g = smooth(3, 3)
    env = UnknownMapEnv(TABLE, misclass=0.1)
    wrong = total = 0
    for seed in range(300):
        env.reset(g, (1, 1), (2, 2), seed=seed)
        wrong += int((env.belief != Terrain.SMOOTH).sum())
        total += 9
    assert abs(wrong / total - 0.1) < 0.02
