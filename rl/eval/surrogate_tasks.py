#!/usr/bin/env python3
"""Run policies on the surrogate with the same fixed tasks as the Gazebo comparison (sim-to-sim gap).

Each task is repeated `reps` times with different surrogate noise / gains / gait phase.
usage: surrogate_tasks.py tasks.json [policy.npz ...] [--reps 10]
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from shellbot_rl.env import KnownMapNavEnv
from shellbot_rl.evaluate import run_episode, summarise
from shellbot_rl.policies import GoToGoalPolicy, PotentialFieldPolicy, NumpyMLPPolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tasks')
    ap.add_argument('policies', nargs='*')
    ap.add_argument('--reps', type=int, default=10)
    ap.add_argument('--timeout-rule', action='store_true', help='use the Gazebo timeout 120 + 4 d / 0.045')
    a = ap.parse_args()
    tasks = json.load(open(a.tasks))
    pols = [GoToGoalPolicy(), PotentialFieldPolicy()] + [NumpyMLPPolicy(p) for p in a.policies]
    names = ['go_to_goal', 'potential_field'] + [os.path.basename(p) for p in a.policies]
    for name, pol in zip(names, pols):
        res = []
        per_task = []
        for t in tasks:
            env = KnownMapNavEnv(seed=100 + t['id'])
            if a.timeout_rule:
                env.max_steps = int((120 + 4 * t['straight'] / 0.045) / env.control_dt)
            rr = [run_episode(env, pol, start=t['start'], goal=t['goal'], seed=1000 * t['id'] + k)
                  for k in range(a.reps)]
            res += rr
            per_task.append(sum(r['success'] for r in rr))
        s = summarise(res)
        print(json.dumps({'policy': name, **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()},
                          'successes_per_task': per_task}))


if __name__ == '__main__':
    main()
