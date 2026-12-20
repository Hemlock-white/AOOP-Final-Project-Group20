"""Behaviour cloning (and optional DAgger) for the gait-style navigation policy.

    python -m ml.train_bc --stage 1 [--epochs 30] [--dagger 0] [--out ml/checkpoints/bc_stage1.pt]

Loop: demos_train.npz -> tensors -> per minibatch a random symmetry of the square (8
rotations / mirrors of patch, dist, goal and move direction; the cost model is symmetric) ->
cross-entropy over the 32 actions, Adam -> after every epoch a closed-loop run on the VAL maps;
the checkpoint with the best "success weighted by time efficiency" (STE = mean over episodes of
t_expert / t for successes, 0 for failures) is kept. Test maps are never used here.

DAgger (--dagger R): R rounds of (roll out the current policy on train maps, label every
visited state with the expert's action computed on the TRUE map, add to the data, train on).
"""

import argparse
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch
from torch import nn

from .collect import DATA, SPLITS, make_env, rollout_expert, stack
from .env import DIRS
from .evaluate import expert_time, load_maps, rollout
from .expert import Expert
from .policy import BCPolicy, PolicyNet
from .styles import SpeedTable

CKPT = Path(__file__).with_name("checkpoints")

# --- symmetries of the square -------------------------------------------------------------
MATS = [np.array(m) for m in ([[1, 0], [0, 1]], [[0, -1], [1, 0]], [[-1, 0], [0, -1]],
                              [[0, 1], [-1, 0]], [[-1, 0], [0, 1]], [[1, 0], [0, -1]],
                              [[0, 1], [1, 0]], [[0, -1], [-1, 0]])]


def _sym_tables(patch, n_styles):
    r = patch // 2
    out = []
    for M in MATS:
        Minv = np.round(np.linalg.inv(M)).astype(int)
        yy, xx = np.mgrid[0:patch, 0:patch]
        src = Minv @ np.stack([xx.ravel() - r, yy.ravel() - r])
        sx, sy = src[0] + r, src[1] + r
        dperm = np.array([DIRS.index(tuple(M @ np.array(v))) for v in DIRS])
        aperm = np.array([dperm[a // n_styles] * n_styles + a % n_styles
                          for a in range(len(DIRS) * n_styles)])
        out.append((torch.as_tensor(sy.reshape(patch, patch)), torch.as_tensor(sx.reshape(patch, patch)),
                    torch.as_tensor(M, dtype=torch.float32), torch.as_tensor(aperm)))
    return out


def apply_sym(sym, patch, dist, goal, action):
    sy, sx, M, aperm = sym
    return patch[:, sy, sx], dist[:, sy, sx], goal @ M.T, aperm[action]


# --- data -----------------------------------------------------------------------------------
def load_demos(path):
    d = np.load(path)
    return {k: d[k] for k in d.files}


def concat(a, b):
    return {k: np.concatenate([a[k], b[k]]) for k in a}


def to_tensors(d):
    return (torch.as_tensor(d["patch"]), torch.as_tensor(d["dist"].astype(np.float32)),
            torch.as_tensor(d["style"].astype(np.int64)), torch.as_tensor(d["goal"]),
            torch.as_tensor(d["action"].astype(np.int64)))


# --- closed-loop validation -------------------------------------------------------------------
def val_score(net, stage, maps, repeats=2, max_maps=60):
    grids, starts, goals = maps
    table = SpeedTable.load()
    env = make_env(stage, table)
    pol = BCPolicy(net)
    ste, succ = [], []
    for i in range(min(max_maps, len(grids))):
        t_exp = expert_time(grids[i], starts[i], goals[i], table, env.fail_penalty)
        for r in range(repeats):
            res = rollout(pol, env, grids[i], starts[i], goals[i], seed=50_000 + 100 * i + r)
            succ.append(res["success"])
            ste.append(t_exp / res["t"] if res["success"] else 0.0)
    net.train()
    return float(np.mean(ste)), float(np.mean(succ))


def train(net, data, stage, val_maps, epochs, lr, batch=256, log=print, best=None):
    tensors = to_tensors(data)
    n = len(tensors[0])
    syms = _sym_tables(tensors[0].shape[1], net.n_styles)
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    lossf = nn.CrossEntropyLoss()
    best = best or (-1.0, None)
    for ep in range(epochs):
        net.train()
        perm = torch.randperm(n)
        tot, correct = 0.0, 0
        t0 = time.time()
        for b in range(0, n, batch):
            idx = perm[b:b + batch]
            patch, dist, style, goal, action = (x[idx] for x in tensors)
            patch, dist, goal, action = apply_sym(syms[np.random.randint(8)], patch, dist, goal, action)
            logits = net(patch, dist, style, goal)
            loss = lossf(logits, action)
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += loss.item() * len(idx)
            correct += (logits.argmax(1) == action).sum().item()
        sched.step()
        ste, succ = val_score(net, stage, val_maps)
        log(f"epoch {ep:2d} loss {tot / n:.3f} train acc {correct / n:.3f} "
            f"val success {succ:.3f} STE {ste:.3f} ({time.time() - t0:.0f} s)")
        if ste > best[0]:
            best = (ste, {k: v.clone() for k, v in net.state_dict().items()})
    return best


# --- DAgger -----------------------------------------------------------------------------------
def _dagger_map(args):
    stage, ckpt, i, grid, start, goal, seed = args
    torch.set_num_threads(1)
    table = SpeedTable.load()
    env = make_env(stage, table, fail_mode="penalty", fail_penalty=0.0)
    ex = Expert(grid, goal, table)
    pol = BCPolicy.load(ckpt)
    env.reset(grid, start, goal, seed=seed)
    pol.reset(env)
    rows = rollout_expert(env, ex, grid, start, goal, seed, policy=pol,
                          max_steps=3 * (grid.shape[0] + grid.shape[1]))
    return rows, [i] * len(rows)


def dagger_data(stage, ckpt, maps, round_idx, n_maps=400, workers=1):
    grids, starts, goals = maps
    rng = np.random.default_rng(round_idx)
    ids = rng.choice(len(grids), size=min(n_maps, len(grids)), replace=False)
    jobs = [(stage, str(ckpt), int(i), grids[i], starts[i], goals[i], 7000 * round_idx + int(i))
            for i in ids]
    if workers <= 1:
        res = [_dagger_map(j) for j in jobs]
    else:
        with Pool(workers) as pool:
            res = pool.map(_dagger_map, jobs)
    rows = [r for rr, _ in res for r in rr]
    return stack(rows, [m for _, mm in res for m in mm])


def save(state_dict, path, meta):
    path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(state_dict=state_dict, net_kwargs=dict(n_styles=4), meta=meta), path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--stage", type=int, default=1, choices=(1, 2))
    p.add_argument("--epochs", type=int, default=25)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--dagger", type=int, default=0)
    p.add_argument("--dagger-epochs", type=int, default=8)
    p.add_argument("--out", default=None)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--threads", type=int, default=2)
    p.add_argument("--workers", type=int, default=1, help="processes for DAgger rollouts")
    p.add_argument("--init", default=None, help="start from this checkpoint (with --epochs 0: "
                   "skip BC and go straight to DAgger)")
    a = p.parse_args()
    torch.manual_seed(a.seed)
    np.random.seed(a.seed)
    torch.set_num_threads(a.threads)
    d = DATA / f"stage{a.stage}"
    data = load_demos(d / "demos_train.npz")
    val_maps = load_maps(a.stage, "val")
    out = Path(a.out) if a.out else CKPT / f"bc_stage{a.stage}.pt"
    log_lines = []

    def log(s):
        print(s, flush=True)
        log_lines.append(s)

    log(f"stage {a.stage}: {len(data['action'])} train samples, {SPLITS['train'][0]} maps")
    net = PolicyNet()
    if a.init:
        net.load_state_dict(torch.load(a.init, map_location="cpu", weights_only=False)["state_dict"])
        log(f"initialised from {a.init}")
    if a.epochs > 0:
        best = train(net, data, a.stage, val_maps, a.epochs, a.lr, log=log)
        save(best[1], out, dict(val_ste=best[0], log=log_lines, dagger_rounds=0))
        log(f"BC best val STE {best[0]:.3f} -> {out}")
    else:
        best = (None, {k: v.clone() for k, v in net.state_dict().items()})
    if a.dagger:
        train_maps = load_maps(a.stage, "train")
        net.load_state_dict(best[1])
        dag_out = out.with_name(out.stem + "_dagger.pt")
        tmp = out.with_name(out.stem + "_tmp.pt")
        best_d = (-1.0, None)
        for r in range(1, a.dagger + 1):
            save(net.state_dict(), tmp, {})
            extra = dagger_data(a.stage, tmp, train_maps, r, workers=a.workers)
            torch.set_num_threads(a.threads)   # the in-process rollouts set it to 1
            data = concat(data, extra)
            log(f"DAgger round {r}: +{len(extra['action'])} labelled states "
                f"-> {len(data['action'])} samples")
            best_d = train(net, data, a.stage, val_maps, a.dagger_epochs, a.lr / 2, log=log,
                           best=best_d)
            net.load_state_dict(best_d[1])
        save(best_d[1], dag_out, dict(val_ste=best_d[0], log=log_lines, dagger_rounds=a.dagger))
        tmp.unlink(missing_ok=True)
        log(f"DAgger best val STE {best_d[0]:.3f} -> {dag_out}")


if __name__ == "__main__":
    main()
