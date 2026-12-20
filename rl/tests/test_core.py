import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shellbot_rl import obs as O
from shellbot_rl.maps import OccupancyMap, RandomMapGenerator
from shellbot_rl.robot import HexapodSurrogate, normalise_command, MAX_LINEAR_MPS
from shellbot_rl.policies import GoToGoalPolicy, PotentialFieldPolicy, NumpyMLPPolicy, Policy


def box_room(size=4.0, res=0.05):
    n = int(size / res)
    occ = np.zeros((n, n), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    return OccupancyMap(occ, res, (0.0, 0.0))


def test_packaged_map_loads_and_matches_world():
    m = OccupancyMap.packaged()
    assert m.res == pytest.approx(0.05)
    # the robot spawns at the origin of the Gazebo world: free with room for the legs
    assert m.clearance(0.0, 0.0) > 0.5
    # a wall block of new_world.world sits at (4.46, 0.48)
    assert m.clearance(4.46, 0.48) < 0.3


def test_raycast_box_room():
    m = box_room()
    r = m.raycast(2.0, 2.0, np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]), 5.0)
    # walls are cells 0 and n-1: their inner face is 0.05 m from the border
    assert np.allclose(r, 1.95, atol=0.05)


def test_clearance_and_reachability():
    m = box_room()
    assert m.clearance(2.0, 2.0) == pytest.approx(1.95, abs=0.06)
    assert m.reachable((1.0, 1.0), (3.0, 3.0), 0.3)
    occ = m.occ.copy()
    occ[:, 40] = True  # split the room
    m2 = OccupancyMap(occ, 0.05, (0, 0))
    assert not m2.reachable((1.0, 1.0), (3.0, 3.0), 0.3)


def test_random_maps_have_free_space():
    g = RandomMapGenerator()
    rng = np.random.default_rng(0)
    for _ in range(5):
        m = g.sample(rng)
        assert len(m.free_cells(0.4)) > 50


def test_normalise_command_matches_trajectory_handler():
    ux, uy, uz = normalise_command(0.05, 0.0, 0.15)
    scale = 0.05 / 0.06 + 0.15 / (math.pi / 10)
    assert ux == pytest.approx(0.05 / 0.06 / scale)
    assert uz == pytest.approx(0.15 / (math.pi / 10) / scale)
    assert normalise_command(0.03, 0, 0) == pytest.approx((0.5, 0, 0))


def test_surrogate_speed_in_measured_range():
    rng = np.random.default_rng(1)
    for _ in range(10):
        r = HexapodSurrogate(rng)
        r.reset(0, 0, 0)
        r.command(0.05, 0, 0)
        for _ in range(200):
            r.step(0.1)
        v = r.x / 20.0
        assert 0.035 < v < 0.05   # Gazebo: 0.0446 m/s at the 0.05 command


def test_surrogate_finishes_phase_after_stop():
    r = HexapodSurrogate(np.random.default_rng(2), randomise=False)
    r.reset(0, 0, 0)
    r.command(0.06, 0, 0)
    r.step(0.3)
    r.command(0, 0, 0)
    x0 = r.x
    for _ in range(20):
        r.step(0.1)
    # the rest of the phase (0.7 s) is still walked, then it stops
    assert r.x - x0 == pytest.approx(0.7 * 0.06 * 0.9, rel=0.05)
    x1 = r.x
    r.step(1.0)
    assert r.x == x1


def test_obs_layout():
    ranges = np.full(O.N_BEAMS, 5.0)
    ranges[180] = 0.5   # beam at angle 0 (straight ahead)
    o = O.build_obs(ranges, (1.0, 0.0), np.zeros(3))
    assert o.shape == (O.OBS_DIM,)
    k = int(((0.0 + math.pi) % (2 * math.pi)) // (2 * math.pi / O.N_SECTORS))
    assert o[k] == pytest.approx(0.5 / O.OBS_RANGE)
    assert o[O.N_SECTORS + 1] == pytest.approx(1.0)  # cos of goal bearing
    # Gazebo layout: 360 samples over [-pi, pi] inclusive, inf for no return
    ang = np.linspace(-math.pi, math.pi, 360)
    rr = np.full(360, np.inf)
    o2 = O.build_obs(rr, (1.0, 0.0), np.zeros(3), angles=ang)
    assert np.all(o2[:O.N_SECTORS] == pytest.approx(1.0))


def test_policies_follow_interface():
    o = O.build_obs(np.full(O.N_BEAMS, 5.0), (2.0, 0.0), np.zeros(3))
    for p in (GoToGoalPolicy(), PotentialFieldPolicy()):
        assert isinstance(p, Policy)
        a = p.act(o)
        assert a.shape == (3,) and np.all(np.abs(a) <= 1)
        assert a[0] > 0.5   # goal straight ahead, nothing in the way


def test_numpy_mlp_policy(tmp_path):
    rng = np.random.default_rng(0)
    W0, b0 = rng.normal(size=(8, O.OBS_DIM)), rng.normal(size=8)
    Wo, bo = rng.normal(size=(3, 8)), rng.normal(size=3)
    p = tmp_path / 'a.npz'
    np.savez(p, n_layers=np.array(1), activation=np.array('tanh'), W0=W0, b0=b0, Wout=Wo, bout=bo)
    pol = NumpyMLPPolicy(str(p))
    x = rng.normal(size=O.OBS_DIM)
    assert pol.act(x) == pytest.approx(np.clip(Wo @ np.tanh(W0 @ x + b0) + bo, -1, 1), rel=1e-5)
