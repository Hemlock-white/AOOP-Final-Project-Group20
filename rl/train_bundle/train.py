#!/usr/bin/env python3
"""PPO on the ShellBot 2D surrogate (CPU). Saves checkpoints, logs, an exported numpy actor and
surrogate evaluations into --out. Uploading is done by run.sh (hf_upload.py), plus optional
periodic uploads from here (--upload-every-min) so a crash does not lose everything.

usage: train.py --out runs/ppo1 --total-steps 20000000 --n-envs 32 --max-minutes 100
"""
import argparse
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))  # the bundle's parent holds shellbot_rl

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import SubprocVecEnv, DummyVecEnv, VecMonitor

from shellbot_rl.env import make_env
from shellbot_rl.evaluate import evaluate
from shellbot_rl.export import export_sb3_actor
from shellbot_rl.policies import GoToGoalPolicy, PotentialFieldPolicy, SB3Policy


def env_fn(kind, seed):
    def _f():
        return Monitor(make_env(kind, seed=seed), info_keywords=('success', 'collision'))
    return _f


class TrainLogger(BaseCallback):
    """Checkpoints, JSON-lines log, surrogate evaluation, time limit, periodic upload."""

    def __init__(self, out, ckpt_every, eval_every, max_minutes, upload_every_min, eval_n):
        super().__init__()
        self.out = out
        self.ckpt_every = ckpt_every
        self.eval_every = eval_every
        self.max_s = max_minutes * 60.0
        self.upload_s = upload_every_min * 60.0 if upload_every_min > 0 else None
        self.eval_n = eval_n
        self.t0 = time.time()
        self.last_upload = time.time()
        self.next_ckpt = ckpt_every
        self.next_eval = eval_every
        self.ep_buf = []
        self.n_episodes = 0
        self.log = open(os.path.join(out, 'train_log.jsonl'), 'a')

    def _on_step(self):
        for info in self.locals.get('infos', []):
            if 'episode' in info:
                self.n_episodes += 1
                self.ep_buf.append((info['episode']['r'], info['episode']['l'],
                                    float(info.get('success', 0)), float(info.get('collision', 0))))
        n = self.num_timesteps
        if n >= self.next_ckpt:
            self.next_ckpt += self.ckpt_every
            self.model.save(os.path.join(self.out, 'checkpoints', 'ppo_%09d' % n))
            self._write_log(n)
        if n >= self.next_eval:
            self.next_eval += self.eval_every
            self._eval(n)
        if self.upload_s and time.time() - self.last_upload > self.upload_s:
            self.last_upload = time.time()
            upload(self.out, background=True)
        if time.time() - self.t0 > self.max_s:
            print('time limit reached at %d steps' % n, flush=True)
            return False
        return True

    def _write_log(self, n):
        if not self.ep_buf:
            return
        a = np.array(self.ep_buf[-2000:])
        rec = {'steps': int(n), 'wall_s': round(time.time() - self.t0, 1), 'episodes': self.n_episodes,
               'ep_rew': float(a[:, 0].mean()), 'ep_len': float(a[:, 1].mean()),
               'success': float(a[:, 2].mean()), 'collision': float(a[:, 3].mean()),
               'fps': round(n / max(1.0, time.time() - self.t0), 1)}
        self.log.write(json.dumps(rec) + '\n')
        self.log.flush()
        print(rec, flush=True)
        self.ep_buf = self.ep_buf[-2000:]

    def _eval(self, n):
        res = {}
        for kind in ('known', 'random'):
            s, _ = evaluate(lambda: make_env(kind, seed=12345), SB3Policy(self.model), n=self.eval_n)
            res[kind] = s
        rec = {'steps': int(n), 'eval': res}
        self.log.write(json.dumps(rec) + '\n')
        self.log.flush()
        print(rec, flush=True)


def upload(out, background=False):
    if not (os.environ.get('HF_REPO') and os.environ.get('HF_TOKEN')):
        return
    cmd = [sys.executable, os.path.join(HERE, 'hf_upload.py'), out, os.path.basename(out.rstrip('/'))]
    if background:
        subprocess.Popen(cmd)
    else:
        subprocess.call(cmd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--env', default='mixed', choices=['known', 'random', 'mixed'])
    ap.add_argument('--total-steps', type=int, default=2_000_000)
    ap.add_argument('--n-envs', type=int, default=4)
    ap.add_argument('--n-steps', type=int, default=512)
    ap.add_argument('--batch-size', type=int, default=4096)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--gamma', type=float, default=0.995)
    ap.add_argument('--ent-coef', type=float, default=0.003)
    ap.add_argument('--net', default='256,256')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--ckpt-every', type=int, default=500_000)
    ap.add_argument('--eval-every', type=int, default=1_000_000)
    ap.add_argument('--eval-n', type=int, default=50)
    ap.add_argument('--max-minutes', type=float, default=100.0)
    ap.add_argument('--upload-every-min', type=float, default=0.0)
    ap.add_argument('--torch-threads', type=int, default=int(os.environ.get('TORCH_THREADS', '2')))
    ap.add_argument('--dummy', action='store_true', help='DummyVecEnv (no subprocesses)')
    args = ap.parse_args()

    torch.set_num_threads(args.torch_threads)
    os.makedirs(os.path.join(args.out, 'checkpoints'), exist_ok=True)
    with open(os.path.join(args.out, 'config.json'), 'w') as f:
        json.dump(vars(args), f, indent=1)

    # baselines on the surrogate, once, for reference
    base = {}
    for name, pol in (('go_to_goal', GoToGoalPolicy()), ('potential_field', PotentialFieldPolicy())):
        base[name] = {k: evaluate(lambda: make_env(k, seed=12345), pol, n=args.eval_n)[0] for k in ('known', 'random')}
    with open(os.path.join(args.out, 'baselines_surrogate.json'), 'w') as f:
        json.dump(base, f, indent=1)
    print('baselines', base, flush=True)

    fns = [env_fn(args.env, args.seed * 1000 + i) for i in range(args.n_envs)]
    venv = DummyVecEnv(fns) if args.dummy else SubprocVecEnv(fns, start_method='fork')
    net = [int(x) for x in args.net.split(',')]
    model = PPO('MlpPolicy', venv, n_steps=args.n_steps, batch_size=args.batch_size, n_epochs=5,
                learning_rate=args.lr, gamma=args.gamma, gae_lambda=0.95, ent_coef=args.ent_coef,
                clip_range=0.2, policy_kwargs=dict(net_arch=dict(pi=net, vf=net)),
                seed=args.seed, verbose=0, device='cpu')
    cb = TrainLogger(args.out, args.ckpt_every, args.eval_every, args.max_minutes,
                     args.upload_every_min, args.eval_n)
    t0 = time.time()
    model.learn(total_timesteps=args.total_steps, callback=cb)
    cb._write_log(model.num_timesteps)
    model.save(os.path.join(args.out, 'final_model'))
    export_sb3_actor(model, os.path.join(args.out, 'policy_actor.npz'))
    final = {k: evaluate(lambda: make_env(k, seed=777), SB3Policy(model), n=max(100, args.eval_n))[0]
             for k in ('known', 'random')}
    summary = {'steps': int(model.num_timesteps), 'wall_s': round(time.time() - t0, 1),
               'final_eval_surrogate': final, 'baselines_surrogate': base}
    with open(os.path.join(args.out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    print('summary', summary, flush=True)
    venv.close()


if __name__ == '__main__':
    main()
