import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
gym = pytest.importorskip('gymnasium')

from shellbot_rl.env import make_env, KnownMapNavEnv
from shellbot_rl.evaluate import run_episode
from shellbot_rl.policies import GoToGoalPolicy
from shellbot_rl.robot import ROBOT_RADIUS


@pytest.mark.parametrize('kind', ['known', 'random', 'mixed'])
def test_env_api(kind):
    env = make_env(kind, seed=0)
    o, _ = env.reset(seed=0)
    assert env.observation_space.contains(o)
    for _ in range(20):
        o, r, term, trunc, info = env.step(env.action_space.sample())
        assert env.observation_space.contains(o)
        if term or trunc:
            env.reset()


def test_goal_reached_in_open_space():
    env = KnownMapNavEnv(seed=0, randomise=False)
    res = run_episode(env, GoToGoalPolicy(), start=(0.0, 0.0, 0.0), goal=(1.5, 0.0))
    assert res['success'] and not res['collision']
    assert 1.2 < res['path_len'] < 1.4  # stops 0.25 m short (goal tolerance)
    # ~0.054 m/s nominal: about 30 s for 1.25 m (goal tolerance 0.25)
    assert 20 < res['time'] < 45


def test_collision_terminates():
    env = KnownMapNavEnv(seed=0, randomise=False)
    # drive straight into the wall at x ~ 4.4 (new_world.world blocks)
    env.set_task((3.4, 0.5, 0.0), (6.0, 0.5))
    env.reset()
    done = False
    while not done:
        _, r, term, trunc, info = env.step(np.array([1.0, 0, 0]))
        done = term or trunc
    assert info['collision'] and r < -5
