"""Planner policies (same Policy interface as BC).

ExpertPolicy        oracle: cost-to-go on the TRUE map (stage 2: privileged, an upper bound)
BeliefReplanner     cost-to-go on the belief map, unknown terrain assumed smooth (optimistic),
                    replanned whenever the belief changes; on a known map = ExpertPolicy
AlwaysNormalPolicy  least-time route on the belief with the style fixed to normal
RuleBasedPolicy     geometric shortest path on the belief + style looked up from the terrain
                    of the next cell (best style per terrain on long stretches; normal if unknown)
"""

import numpy as np

from .env import FREE, N_DIRS, N_TERRAIN, UNKNOWN, decode, encode, move_target
from .expert import Expert
from .policy import Policy
from .styles import SpeedTable


def optimistic(belief, assume=0):
    """Belief -> plannable map: unknown and free-unknown cells get terrain `assume` (smooth)."""
    g = belief.copy()
    g[(g == UNKNOWN) | (g == FREE)] = assume
    return g


class ExpertPolicy(Policy):
    name = "expert (oracle)"

    def reset(self, env):
        self.env = env
        self.expert = Expert(env.grid, env.goal, env.table, env.fail_penalty)

    def act(self, obs):
        e = self.env
        return self.expert.best_action(e.x, e.y, e.style)


class BeliefReplanner(Policy):
    name = "belief replanner"

    def __init__(self, styles=None):
        self.styles = styles          # None = all styles; else list of style ids allowed

    def reset(self, env):
        self.env = env
        t = env.table
        if self.styles is None:
            self.table, self.style_ids = t, list(range(t.n_styles))
        else:
            self.style_ids = list(self.styles)
            sub = [t.styles[i] for i in self.style_ids]
            self.table = SpeedTable(t.cell_size, t.switch_time,
                                    [type(s)(k, s.name, s.speed, s.fail_rate, s.source)
                                     for k, s in enumerate(sub)], t.terrains)
        self._key = None

    def act(self, obs):
        e = self.env
        key = e.belief.tobytes()
        if key != self._key:
            self.expert = Expert(optimistic(e.belief), e.goal, self.table, e.fail_penalty)
            self._key = key
        s_local = self.style_ids.index(e.style) if e.style in self.style_ids else 0
        a = self.expert.best_action(e.x, e.y, s_local)
        if a is None:
            return encode(0, self.style_ids[0], e.table.n_styles)
        d, s = decode(a, self.table.n_styles)
        return encode(d, self.style_ids[s], e.table.n_styles)


class AlwaysNormalPolicy(BeliefReplanner):
    name = "always normal"

    def __init__(self):
        super().__init__(styles=[1])


class RuleBasedPolicy(Policy):
    name = "rule-based"

    def reset(self, env):
        self.env = env
        t = env.table
        best = t.best_style_per_terrain(env.fail_penalty)
        self.style_of = {k: t.style(best[name]).index for k, name in enumerate(t.terrains)}

    def act(self, obs):
        e = self.env
        d_field = e.dist_field()
        best_d, best_v = 0, np.inf
        for d in range(N_DIRS):
            tgt = move_target(e.belief, e.x, e.y, d)
            if tgt is None:
                continue
            v = d_field[tgt[1], tgt[0]] + (1e-3 if d % 2 else 0.0)   # tie -> straight move
            if v < best_v:
                best_d, best_v = d, v
        tgt = move_target(e.belief, e.x, e.y, best_d)
        code = int(e.belief[tgt[1], tgt[0]]) if tgt else 0
        style = self.style_of.get(code, 1) if code < N_TERRAIN else 1
        return encode(best_d, style, e.table.n_styles)

