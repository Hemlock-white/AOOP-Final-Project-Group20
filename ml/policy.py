"""BC policy network.

PolicyNet(obs) -> logits (B, 5)
    patch (B,9,9) int -> one-hot (B,5,9,9) -> Conv(5->16,3) -> Conv(16->32,3) -> flatten
    concat [mode one-hot (2), goal dx,dy scaled (2)] -> MLP 128 -> 5 logits
act(net, obs) -> int  (argmax; used in rollouts)
"""

import torch
from torch import nn


class PolicyNet(nn.Module):
    def __init__(self, n_terrain=5, n_actions=5):
        super().__init__()
        raise NotImplementedError

    def forward(self, patch, mode, goal):
        raise NotImplementedError


def act(net, obs):
    raise NotImplementedError
