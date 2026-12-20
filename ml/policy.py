"""Policy interface and the behaviour-cloning policy.

    Policy (abstract)    reset(env) once per episode, act(obs) -> action
      BCPolicy           PolicyNet on the observation only (+ action mask from the belief patch)
      baselines.py       ExpertPolicy, BeliefReplanner, AlwaysNormalPolicy, RuleBasedPolicy

`reset(env)` hands the policy the episode: the BC policy uses nothing from it; planners read
the belief map, the goal and the speed table; only ExpertPolicy (the oracle) reads env.grid.

PolicyNet(patch, dist, style, goal) -> logits (B, 8 * n_styles), action = direction * S + style
    patch (B,P,P) codes -> one-hot (B,9,P,P), + dist/P channel -> 3 convs -> flatten
    concat [style one-hot (S), goal offset / 24 (2), |goal| / 24 (1)] -> MLP 256 -> logits
"""

from abc import ABC, abstractmethod

import numpy as np
import torch
from torch import nn

from .env import DIRS, N_CODES, N_DIRS, OBSTACLE, PATCH


class Policy(ABC):
    name = "policy"

    def reset(self, env):
        """Called after env.reset(); default: nothing to prepare."""

    @abstractmethod
    def act(self, obs):
        """Observation dict -> action int."""


class PolicyNet(nn.Module):
    def __init__(self, n_styles=4, patch=PATCH, width=32, hidden=256):
        super().__init__()
        self.n_styles = n_styles
        c_in = N_CODES + 1
        self.conv = nn.Sequential(
            nn.Conv2d(c_in, width, 3, padding=1), nn.ReLU(),
            nn.Conv2d(width, width, 3, padding=1), nn.ReLU(),
            nn.Conv2d(width, width, 3, padding=1, stride=2), nn.ReLU())
        n_conv = width * ((patch + 1) // 2) ** 2
        self.mlp = nn.Sequential(
            nn.Linear(n_conv + n_styles + 3, hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.ReLU(),
            nn.Linear(hidden, N_DIRS * n_styles))

    def forward(self, patch, dist, style, goal):
        x = nn.functional.one_hot(patch.long(), N_CODES).permute(0, 3, 1, 2).float()
        x = torch.cat([x, (dist.float() / PATCH).unsqueeze(1)], 1)
        h = self.conv(x).flatten(1)
        g = goal.float() / 24.0
        extra = torch.cat([nn.functional.one_hot(style.long(), self.n_styles).float(), g,
                           g.norm(dim=1, keepdim=True)], 1)
        return self.mlp(torch.cat([h, extra], 1))


def direction_mask(patch):
    """(8,) bool: moves that the belief patch allows (no obstacle / outside, no corner cut)."""
    r = patch.shape[0] // 2
    ok = np.ones(N_DIRS, bool)
    for d, (dx, dy) in enumerate(DIRS):
        if patch[r + dy, r + dx] == OBSTACLE:
            ok[d] = False
        elif dx and dy and (patch[r, r + dx] == OBSTACLE or patch[r + dy, r] == OBSTACLE):
            ok[d] = False
    return ok


def obs_to_tensors(obs_list):
    return (torch.as_tensor(np.stack([o["patch"] for o in obs_list])),
            torch.as_tensor(np.stack([o["dist"] for o in obs_list]).astype(np.float32)),
            torch.as_tensor(np.array([o["style"] for o in obs_list])),
            torch.as_tensor(np.stack([o["goal"] for o in obs_list])))


class BCPolicy(Policy):
    name = "BC"

    def __init__(self, net, mask=True):
        self.net = net.eval()
        self.mask = mask

    @classmethod
    def load(cls, path, **kw):
        ck = torch.load(path, map_location="cpu", weights_only=False)
        net = PolicyNet(**ck.get("net_kwargs", {}))
        net.load_state_dict(ck["state_dict"])
        return cls(net, **kw)

    @torch.no_grad()
    def act(self, obs):
        logits = self.net(*obs_to_tensors([obs]))[0].numpy()
        if self.mask:
            m = np.repeat(direction_mask(obs["patch"]), self.net.n_styles)
            logits = np.where(m, logits, -np.inf)
        return int(np.argmax(logits))
