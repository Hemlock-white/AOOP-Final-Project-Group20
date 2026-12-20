"""GIF animations of a policy (default: the expert), one frame per move.

    python -m ml.animate            # 3 hand-made maps, 2 random test maps (stage 1), 1 stage-2 run
                                    # -> ml/reports/gifs/*.gif

Stage 1 frames: the true map, the path so far coloured by gait style, the robot, the goal, and a
caption with the move number, current style and elapsed time. Stage 2 frames add the belief map
(what the robot has seen so far) next to the true map. The demo rollouts draw no falls.
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
from PIL import Image  # noqa: E402

from .baselines import ExpertPolicy  # noqa: E402
from .env import KnownMapEnv, UnknownMapEnv  # noqa: E402
from .render import CODE_COLOURS, CODE_NAMES, STYLE_COLOURS, STYLE_NAMES  # noqa: E402
from .styles import SpeedTable  # noqa: E402

GIFS = Path(__file__).with_name("reports") / "gifs"
CMAP = ListedColormap(CODE_COLOURS)


def run_episode(env, policy, grid, start, goal, seed=0):
    """Frames data: list of (cells so far, styles so far, belief copy, t, n_switch)."""
    env.reset(grid, start, goal, seed=seed)
    policy.reset(env)
    obs = env.observe()
    cells, styles = [(env.x, env.y)], [env.style]
    frames = [(list(cells), list(styles), env.belief.copy(), env.t, 0)]
    while not env.done:
        obs, _, _, info = env.step(policy.act(obs))
        cells.append((env.x, env.y))
        styles.append(env.style)
        frames.append((list(cells), list(styles), env.belief.copy(), env.t, env.n_switch))
    return frames, info


def _setup_axis(ax, img, title):
    h, w = img.shape
    im = ax.imshow(img, cmap=CMAP, vmin=-0.5, vmax=len(CODE_COLOURS) - 0.5, interpolation="nearest")
    ax.set_xticks(np.arange(-0.5, w, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, h, 1), minor=True)
    ax.grid(which="minor", color="#00000012", linewidth=0.4)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title(title, fontsize=8)
    return im


def make_gif(grid, start, goal, frames, title, path, show_belief=False, ms=220, hold_ms=1800):
    grid = np.asarray(grid)
    n_pan = 2 if show_belief else 1
    h, w = grid.shape
    fig_w = 3.3 * n_pan * max(1.0, w / h) + 1.5
    fig, axes = plt.subplots(1, n_pan, figsize=(fig_w, 3.9), squeeze=False, dpi=80)
    axes = axes[0]
    _setup_axis(axes[0], grid, "true map")
    bel_im = _setup_axis(axes[1], frames[0][2], "what the robot knows") if show_belief else None
    codes = set(np.unique(grid).tolist())
    if show_belief:
        codes |= {7, 8}
    handles = [Patch(color=CODE_COLOURS[c], label=CODE_NAMES[c]) for c in sorted(codes)]
    handles += [plt.Line2D([], [], color=STYLE_COLOURS[i], lw=2.5, label=n)
                for i, n in enumerate(STYLE_NAMES)]
    fig.legend(handles=handles, loc="center right", fontsize=6.5, frameon=False)
    for ax in axes:
        ax.plot(*start, marker="o", color="k", markersize=6, markerfacecolor="w")
        ax.plot(*goal, marker="X", color="k", markersize=8)
    robots = [ax.plot([], [], marker="o", color="k", markersize=7)[0] for ax in axes]
    caption = fig.text(0.02, 0.02, "", fontsize=8, family="monospace")
    fig.suptitle(title, fontsize=8)
    fig.tight_layout(rect=(0, 0.06, 0.80, 1))
    images = []
    drawn = 1
    for cells, styles, belief, t, n_sw in frames:
        for i in range(drawn, len(cells)):
            (x0, y0), (x1, y1) = cells[i - 1], cells[i]
            for ax in axes:
                ax.plot([x0, x1], [y0, y1], color=STYLE_COLOURS[styles[i]], linewidth=2.3,
                        solid_capstyle="round")
        drawn = len(cells)
        x, y = cells[-1]
        for r in robots:
            r.set_data([x], [y])
        if bel_im is not None:
            bel_im.set_data(belief)
        caption.set_text(f"move {len(cells) - 1:3d}   style {STYLE_NAMES[styles[-1]]:8s}"
                         f"   t = {t:6.1f} s   switches {n_sw}")
        fig.canvas.draw()
        rgb = np.asarray(fig.canvas.buffer_rgba())[..., :3]
        images.append(Image.fromarray(rgb).convert("P", palette=Image.Palette.ADAPTIVE, colors=255))
    plt.close(fig)
    path.parent.mkdir(parents=True, exist_ok=True)
    durations = [ms] * (len(images) - 1) + [hold_ms]
    images[0].save(path, save_all=True, append_images=images[1:], duration=durations, loop=0,
                   optimize=True)
    return path.stat().st_size


def main():
    from .terrain import DEFAULT_PARAMS, hand_made_cases, make_map
    p = argparse.ArgumentParser()
    p.add_argument("--out", default=str(GIFS))
    a = p.parse_args()
    out = Path(a.out)
    table = SpeedTable.load()
    status = table.status()
    jobs = [(c["name"], c["grid"], c["start"], c["goal"], 1) for c in hand_made_cases()]
    for i in (0, 1):
        g, s, goal, _ = make_map(np.random.default_rng(20_000 + i), DEFAULT_PARAMS)
        jobs.append((f"random_test_{i}", g, s, goal, 1))
    g, s, goal, _ = make_map(np.random.default_rng(20_002), DEFAULT_PARAMS)
    jobs.append(("random_test_2_unknown_map", g, s, goal, 2))
    for name, g, s, goal, stage in jobs:
        # planners keep the real K (600 s) in their cost; only the fall draws are switched off
        env = (KnownMapEnv if stage == 1 else UnknownMapEnv)(table, draw_falls=False)
        pol = ExpertPolicy()
        if stage == 2:
            from .baselines import BeliefReplanner
            pol = BeliefReplanner()
        frames, info = run_episode(env, pol, g, s, goal)
        who = "expert (known map)" if stage == 1 else "belief replanner (map revealed while moving)"
        title = f"{name}: {who}; speed table {status}"
        size = make_gif(g, s, goal, frames, title, out / f"{name}.gif", show_belief=stage == 2)
        print(f"{name}: {len(frames) - 1} moves, t = {frames[-1][3]:.1f} s, "
              f"switches {frames[-1][4]}, {size / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
