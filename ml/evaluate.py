"""Closed-loop evaluation of every policy on a split.

    python -m ml.evaluate --stage 1 --split test [--ckpt ml/checkpoints/bc_stage1.pt ...]

Each map is run with `--repeats` fall seeds; every method sees the same seeds (common random
numbers). Per method: success rate with a Wilson 95 % interval, falls, timeouts, blocked
moves, time / expert planned time (successful episodes; the expert's planned time is the pure
travel time of its plan on the true map, no falls), STE (success weighted by time efficiency:
mean over all episodes of t_expert_plan / t for successes, 0 for failures), style switches.
Writes ml/results/table_stage<k>_<split>.md and ml/results/rollouts_stage<k>_<split>.npz.
"""

import argparse
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from .baselines import AlwaysNormalPolicy, BeliefReplanner, ExpertPolicy, RuleBasedPolicy
from .collect import DATA, make_env
from .env import DEFAULT_FAIL_PENALTY, move_cost
from .expert import Expert, solve
from .styles import SpeedTable

RESULTS = Path(__file__).with_name("results")


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (max(0.0, c - h), min(1.0, c + h))


def rollout(policy, env, grid, start, goal, seed, keep_path=False):
    obs = env.reset(grid, start, goal, seed=seed)
    policy.reset(env)
    cells, styles = [(env.x, env.y)], [env.style]
    info = {}
    while not env.done:
        obs, _, _, info = env.step(policy.act(obs))
        if keep_path:
            cells.append((env.x, env.y))
            styles.append(env.style)
    fell = info.get("fail") == "fall"
    out = dict(success=bool(info.get("success")), fail=info.get("fail", ""), t=env.t,
               switches=env.n_switch, blocked=env.n_blocked, steps=env.steps,
               fall_terrain=int(env.grid[env.y, env.x]) if fell else -1,
               fall_style=env.style if fell else -1)
    if keep_path:
        out.update(cells=cells, styles=styles, belief=env.belief.copy())
    return out


def expert_time(grid, start, goal, table, fail_penalty):
    """Pure travel time (no fall penalty) of the expert's plan on the true map."""
    ex = Expert(grid, goal, table, fail_penalty)
    actions, cells, styles, _ = solve(grid, start, goal, table, fail_penalty, expert=ex)
    t, s = 0.0, 1
    for a, (x, y) in zip(actions, cells):
        dt, _, _ = move_cost(grid, x, y, s, a, table)
        t += dt
        s = a % table.n_styles
    return t


def load_maps(stage, split):
    m = np.load(DATA / f"stage{stage}" / f"maps_{split}.npz")
    return m["grids"], m["starts"], m["goals"]


def make_policies(stage, ckpts):
    from .policy import BCPolicy
    pols = [ExpertPolicy()]
    if stage == 2:
        pols.append(BeliefReplanner())
    pols += [AlwaysNormalPolicy(), RuleBasedPolicy()]
    for label, path in ckpts:
        p = BCPolicy.load(path)
        p.name = label
        pols.append(p)
    return pols


def _eval_map(args):
    stage, ckpts, i, grid, start, goal, repeats, env_kw = args
    import torch
    torch.set_num_threads(1)
    table = SpeedTable.load()
    env = make_env(stage, table, **env_kw)
    t_exp = expert_time(grid, start, goal, table, env.fail_penalty)
    rows = []
    for pol in make_policies(stage, ckpts):
        for r in range(repeats):
            res = rollout(pol, env, grid, start, goal, seed=100_000 + 1000 * i + r)
            res.update(method=pol.name, map_id=i, repeat=r, t_expert=t_exp)
            rows.append(res)
    return rows


def evaluate(stage, split, ckpts, repeats=5, workers=6, env_kw=None, max_maps=None):
    grids, starts, goals = load_maps(stage, split)
    n = len(grids) if max_maps is None else min(max_maps, len(grids))
    jobs = [(stage, ckpts, i, grids[i], starts[i], goals[i], repeats, env_kw or {})
            for i in range(n)]
    if workers <= 1:
        return [r for j in jobs for r in _eval_map(j)]
    with Pool(workers) as pool:
        rows = [r for rr in pool.map(_eval_map, jobs) for r in rr]
    return rows


def summarise(rows):
    methods = list(dict.fromkeys(r["method"] for r in rows))
    out = []
    for m in methods:
        rr = [r for r in rows if r["method"] == m]
        n = len(rr)
        k = sum(r["success"] for r in rr)
        lo, hi = wilson(k, n)
        ok = [r for r in rr if r["success"]]
        ratio = np.array([r["t"] / r["t_expert"] for r in ok]) if ok else np.array([np.nan])
        out.append(dict(method=m, n=n, success=k / n, lo=lo, hi=hi,
                        falls=sum(r["fail"] == "fall" for r in rr) / n,
                        timeouts=sum(r["fail"] == "timeout" for r in rr) / n,
                        blocked=np.mean([r["blocked"] for r in rr]),
                        ratio=float(np.mean(ratio)), ratio_med=float(np.median(ratio)),
                        switches=np.mean([r["switches"] for r in rr]),
                        ste=float(np.mean([r["t_expert"] / r["t"] if r["success"] else 0.0
                                           for r in rr]))))
    return out


def to_markdown(summary, title, note):
    lines = [f"### {title}", "", note, "",
             "| Method | Episodes | Success [95 % CI] | Falls | Timeouts | Blocked moves / ep | "
             "Time / expert plan (mean, median; successes) | STE | Switches / ep |",
             "|---|---|---|---|---|---|---|---|---|"]
    for s in summary:
        lines.append(f"| {s['method']} | {s['n']} | {100 * s['success']:.1f} % "
                     f"[{100 * s['lo']:.1f}, {100 * s['hi']:.1f}] | {100 * s['falls']:.1f} % | "
                     f"{100 * s['timeouts']:.1f} % | {s['blocked']:.2f} | "
                     f"{s['ratio']:.3f}, {s['ratio_med']:.3f} | {s['ste']:.3f} | {s['switches']:.2f} |")
    return "\n".join(lines) + "\n"


def falls_markdown(rows, table):
    """Where the falls happened: terrain of the cell entered x style used, per method."""
    lines = ["Falls by terrain (style used), all episodes:", ""]
    for m in dict.fromkeys(r["method"] for r in rows):
        rr = [r for r in rows if r["method"] == m and r["fall_terrain"] >= 0]
        if not rr:
            lines.append(f"* {m}: none")
            continue
        cnt = {}
        for r in rr:
            k = (table.terrains[r["fall_terrain"]], table.styles[r["fall_style"]].name)
            cnt[k] = cnt.get(k, 0) + 1
        lines.append(f"* {m}: " + ", ".join(f"{t} ({s}) {v}" for (t, s), v in
                                           sorted(cnt.items(), key=lambda kv: -kv[1])))
    return "\n".join(lines) + "\n"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--stage", type=int, default=1, choices=(1, 2))
    p.add_argument("--split", default="test")
    p.add_argument("--ckpt", action="append", default=[],
                   help="label=path, may be given several times")
    p.add_argument("--repeats", type=int, default=5)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--tag", default="")
    a = p.parse_args()
    ckpts = [tuple(c.split("=", 1)) if "=" in c else ("BC", c) for c in a.ckpt]
    rows = evaluate(a.stage, a.split, ckpts, a.repeats, a.workers)
    table = SpeedTable.load()
    summ = summarise(rows)
    n_maps = len({r["map_id"] for r in rows})
    note = (f"Stage {a.stage}, split `{a.split}`: {n_maps} maps x {a.repeats} fall seeds. "
            f"Speed table: {table.status()} (see ml/speed_table.yaml `source`). "
            f"Fail penalty K = {DEFAULT_FAIL_PENALTY:.0f} s in the planners' cost; a fall ends the episode.")
    md = to_markdown(summ, f"Stage {a.stage} — {a.split}{(' — ' + a.tag) if a.tag else ''}", note)
    md += "\n" + falls_markdown(rows, table)
    RESULTS.mkdir(exist_ok=True)
    name = f"table_stage{a.stage}_{a.split}{('_' + a.tag) if a.tag else ''}"
    (RESULTS / f"{name}.md").write_text(md)
    keys = ["method", "map_id", "repeat", "success", "fail", "t", "t_expert", "switches",
            "blocked", "steps", "fall_terrain", "fall_style"]
    np.savez_compressed(RESULTS / f"rollouts{name[5:]}.npz",
                        **{k: np.array([r[k] for r in rows]) for k in keys})
    print(md)


if __name__ == "__main__":
    main()
