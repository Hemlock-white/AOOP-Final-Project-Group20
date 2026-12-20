"""Export the deterministic actor of an SB3 PPO MlpPolicy (+ VecNormalize stats) to .npz for NumpyMLPPolicy."""
import numpy as np


def export_sb3_actor(model, out_path, vecnormalize=None):
    pol = model.policy
    layers = [m for m in pol.mlp_extractor.policy_net if hasattr(m, 'weight')]
    act_fn = type(pol.mlp_extractor.policy_net[1]).__name__.lower() if len(pol.mlp_extractor.policy_net) > 1 else 'tanh'
    activation = 'tanh' if 'tanh' in act_fn else 'relu'
    d = {'n_layers': np.array(len(layers)), 'activation': np.array(activation)}
    for i, l in enumerate(layers):
        d['W%d' % i] = l.weight.detach().cpu().numpy().astype(np.float64)
        d['b%d' % i] = l.bias.detach().cpu().numpy().astype(np.float64)
    d['Wout'] = pol.action_net.weight.detach().cpu().numpy().astype(np.float64)
    d['bout'] = pol.action_net.bias.detach().cpu().numpy().astype(np.float64)
    if vecnormalize is not None and vecnormalize.norm_obs:
        d['obs_mean'] = vecnormalize.obs_rms.mean.astype(np.float64)
        d['obs_var'] = vecnormalize.obs_rms.var.astype(np.float64)
        d['clip_obs'] = np.array(vecnormalize.clip_obs)
    np.savez(out_path, **d)
    return out_path
