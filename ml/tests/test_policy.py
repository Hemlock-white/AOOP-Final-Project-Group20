"""Policy interface, BC network, symmetry augmentation and baselines."""
import numpy as np
import torch

from ml.baselines import AlwaysNormalPolicy, BeliefReplanner, ExpertPolicy, RuleBasedPolicy
from ml.env import OBSTACLE, KnownMapEnv, UnknownMapEnv, decode
from ml.evaluate import rollout, wilson
from ml.expert import Expert
from ml.policy import BCPolicy, PolicyNet, direction_mask, obs_to_tensors
from ml.styles import SpeedTable
from ml.terrain import DEFAULT_PARAMS, make_map
from ml.train_bc import MATS, _sym_tables, apply_sym

TABLE = SpeedTable.load()


def small_map(seed=3):
    return make_map(np.random.default_rng(seed), dict(DEFAULT_PARAMS, size=14, min_dist=7))


def test_net_output_shape_and_bc_act_respects_mask():
    env = KnownMapEnv(TABLE)
    g = np.zeros((5, 5), np.int8)
    g[2, 3] = OBSTACLE
    obs = env.reset(g, (2, 2), (4, 4))
    net = PolicyNet()
    out = net(*obs_to_tensors([obs, obs]))
    assert out.shape == (2, 32)
    with torch.no_grad():
        net.mlp[-1].bias.zero_()
        net.mlp[-1].bias[0] = 100.0          # wants to go right (blocked)
    a = BCPolicy(net).act(obs)
    assert decode(a, 4)[0] != 0
    m = direction_mask(obs["patch"])
    assert not m[0] and not m[1] and not m[7]  # right and the two diagonals touching it


def test_symmetry_tables_commute_with_the_expert():
    """Rotating / mirroring a map rotates the expert's cost-to-go: augmentation is valid."""
    g, s, goal, _ = small_map()
    V = Expert(g, goal, TABLE).V
    n = g.shape[0]
    c = (n - 1) / 2
    for M in MATS:
        g2 = np.empty_like(g)
        for (y, x), v in np.ndenumerate(g):
            x2, y2 = M @ np.array([x - c, y - c]) + c
            g2[int(round(y2)), int(round(x2))] = v
        gx, gy = M @ np.array([goal[0] - c, goal[1] - c]) + c
        V2 = Expert(g2, (int(round(gx)), int(round(gy))), TABLE).V
        sx, sy = M @ np.array([s[0] - c, s[1] - c]) + c
        assert np.allclose(V2[int(round(sy)), int(round(sx))], V[s[1], s[0]])


def test_apply_sym_moves_patch_and_action_together():
    syms = _sym_tables(11, 4)
    patch = torch.zeros((1, 11, 11), dtype=torch.int8)
    patch[0, 5, 6] = 3                       # right of the centre
    action = torch.tensor([0 * 4 + 2])       # move right, steady
    for sym in syms:
        p2, _, _, a2 = apply_sym(sym, patch, patch.float(), torch.zeros((1, 2)), action)
        from ml.env import DIRS
        d, st = decode(int(a2[0]), 4)
        dx, dy = DIRS[d]
        assert p2[0, 5 + dy, 5 + dx] == 3 and st == 2


def test_baselines_reach_goal_on_known_map():
    g, s, goal, _ = small_map(5)
    env = KnownMapEnv(TABLE, fail_mode="penalty", fail_penalty=0.0)
    for pol in (ExpertPolicy(), BeliefReplanner(), AlwaysNormalPolicy(), RuleBasedPolicy()):
        res = rollout(pol, env, g, s, goal, seed=0)
        assert res["success"], pol.name
    assert rollout(AlwaysNormalPolicy(), env, g, s, goal, 0)["switches"] == 0


def test_belief_replanner_reaches_goal_on_unknown_map():
    g, s, goal, _ = small_map(6)
    env = UnknownMapEnv(TABLE, fail_mode="penalty", fail_penalty=0.0)
    assert rollout(BeliefReplanner(), env, g, s, goal, seed=0)["success"]


def test_wilson_interval():
    lo, hi = wilson(50, 100)
    assert 0.40 < lo < 0.41 and 0.59 < hi < 0.60
