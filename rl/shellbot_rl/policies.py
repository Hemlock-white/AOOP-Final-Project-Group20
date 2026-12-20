"""Policy interface and implementations (pure numpy except SB3Policy).

    Policy.act(obs) -> action in [-1, 1]^3 (vx, vy, wz scaled by obs.VX_MAX, VY_MAX, WZ_MAX)

  GoToGoalPolicy     baseline: turn to the goal and walk, ignores obstacles
  PotentialFieldPolicy baseline: goal attraction + LiDAR sector repulsion (holonomic)
  NumpyMLPPolicy     the trained PPO actor exported to .npz (runs in the ROS container, no torch)
  SB3Policy          wraps a stable-baselines3 model (training machine only)
"""
import math
import numpy as np

from . import obs as O


class Policy(object):
    name = 'policy'

    def reset(self):
        pass

    def act(self, observation):
        raise NotImplementedError


def _goal_from_obs(observation):
    s = O.N_SECTORS
    d = observation[s] * O.GOAL_DIST_SCALE
    return d, math.atan2(observation[s + 2], observation[s + 1])


class GoToGoalPolicy(Policy):
    name = 'go_to_goal'

    def act(self, observation):
        d, ang = _goal_from_obs(observation)
        wz = float(np.clip(2.0 * ang, -1, 1))
        vx = float(np.clip(d, 0, 1)) * max(0.0, math.cos(ang)) ** 2
        return np.array([vx, 0.0, wz], dtype=np.float32)


class PotentialFieldPolicy(Policy):
    """Holonomic: attraction to the goal, repulsion from sectors closer than `influence`."""
    name = 'potential_field'

    def __init__(self, influence=0.8, gain=0.25, radius=0.30):
        self.influence = influence
        self.gain = gain
        self.radius = radius
        w = 2 * math.pi / O.N_SECTORS
        self.sector_angles = -math.pi + w * (np.arange(O.N_SECTORS) + 0.5)

    def act(self, observation):
        d, ang = _goal_from_obs(observation)
        att = np.array([math.cos(ang), math.sin(ang)]) * min(1.0, d)
        r = observation[:O.N_SECTORS] * O.OBS_RANGE - self.radius
        rep = np.zeros(2)
        for k in np.nonzero(r < self.influence)[0]:
            rr = max(r[k], 0.02)
            mag = self.gain * (1.0 / rr - 1.0 / self.influence)
            rep -= mag * np.array([math.cos(self.sector_angles[k]), math.sin(self.sector_angles[k])])
        v = att + rep
        n = np.linalg.norm(v)
        if n > 1:
            v = v / n
        wz = float(np.clip(1.5 * ang, -1, 1)) * 0.5
        return np.array([v[0], v[1], wz], dtype=np.float32)


class NumpyMLPPolicy(Policy):
    """Deterministic actor of an SB3 PPO MlpPolicy, exported by export.export_sb3_actor."""
    name = 'rl_ppo'

    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        n = int(z['n_layers'])
        self.W = [z['W%d' % i] for i in range(n)]
        self.b = [z['b%d' % i] for i in range(n)]
        self.Wout, self.bout = z['Wout'], z['bout']
        self.activation = str(z['activation'])
        self.obs_mean = z['obs_mean'] if 'obs_mean' in z else None
        self.obs_var = z['obs_var'] if 'obs_var' in z else None
        self.clip_obs = float(z['clip_obs']) if 'clip_obs' in z else 10.0

    def act(self, observation):
        x = np.asarray(observation, dtype=np.float64)
        if self.obs_mean is not None:
            x = np.clip((x - self.obs_mean) / np.sqrt(self.obs_var + 1e-8), -self.clip_obs, self.clip_obs)
        for W, b in zip(self.W, self.b):
            x = W @ x + b
            x = np.tanh(x) if self.activation == 'tanh' else np.maximum(x, 0.0)
        a = self.Wout @ x + self.bout
        return np.clip(a, -1.0, 1.0).astype(np.float32)


class SB3Policy(Policy):
    name = 'rl_ppo_sb3'

    def __init__(self, model, vecnormalize=None):
        self.model = model
        self.vn = vecnormalize

    def act(self, observation):
        o = observation
        if self.vn is not None:
            o = self.vn.normalize_obs(o)
        a, _ = self.model.predict(o, deterministic=True)
        return np.clip(a, -1.0, 1.0).astype(np.float32)
