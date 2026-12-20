"""Run any Policy on a surrogate env for a list of tasks; success, time, path length, collisions."""
import math
import numpy as np


def run_episode(env, policy, start=None, goal=None, seed=None):
    if start is not None:
        env.set_task(start, goal)
    o, _ = env.reset(seed=seed)
    policy.reset()
    done = False
    info = {}
    while not done:
        o, r, term, trunc, info = env.step(policy.act(o))
        done = term or trunc
    return {'success': bool(info['success']), 'collision': bool(info['collision']),
            'time': info['time'], 'path_len': info['path_len'], 'min_clearance': info['min_clearance'],
            'straight': math.hypot(env.goal[0] - (start[0] if start else 0), env.goal[1] - (start[1] if start else 0))
            if start is not None else float('nan')}


def summarise(results):
    s = [r for r in results if r['success']]
    return {'n': len(results),
            'success_rate': len(s) / max(1, len(results)),
            'collision_rate': sum(r['collision'] for r in results) / max(1, len(results)),
            'timeout_rate': sum((not r['success']) and (not r['collision']) for r in results) / max(1, len(results)),
            'mean_time_success': float(np.mean([r['time'] for r in s])) if s else float('nan'),
            'mean_path_success': float(np.mean([r['path_len'] for r in s])) if s else float('nan')}


def evaluate(env_factory, policy, n=50, seed=1000):
    env = env_factory()
    res = [run_episode(env, policy, seed=seed + i) for i in range(n)]
    return summarise(res), res
