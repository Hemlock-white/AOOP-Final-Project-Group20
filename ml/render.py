"""Draw a map (true or belief) and a trajectory coloured by gait style.

draw(grid, cells, styles, goal, title, path, table=None, belief=None, start=None)  -> PNG
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

CODE_COLOURS = ["#ecebe4",   # smooth
                "#d2bb8c",   # bumpy
                "#8a6a48",   # rough
                "#9fd3e8",   # slippery
                "#b7dd9e",   # soft
                "#e6a86a",   # slope
                "#2b2b2b",   # obstacle
                "#ffffff",   # unknown (belief)
                "#f7f2c8"]   # free, terrain unknown (belief)
CODE_NAMES = ["smooth", "bumpy", "rough", "slippery", "soft", "slope", "obstacle", "unknown",
              "free (class unknown)"]
STYLE_COLOURS = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd"]
STYLE_NAMES = ["fast", "normal", "steady", "careful"]


def _draw_grid(ax, grid):
    ax.imshow(grid, cmap=ListedColormap(CODE_COLOURS), vmin=-0.5, vmax=len(CODE_COLOURS) - 0.5,
              interpolation="nearest")
    h, w = grid.shape
    ax.set_xticks(np.arange(-0.5, w, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, h, 1), minor=True)
    ax.grid(which="minor", color="#00000014", linewidth=0.5)
    ax.tick_params(which="both", length=0, labelsize=6)


def _draw_path(ax, cells, styles):
    if cells is None or len(cells) < 2:
        return
    for i in range(1, len(cells)):
        (x0, y0), (x1, y1) = cells[i - 1], cells[i]
        c = STYLE_COLOURS[styles[i] % len(STYLE_COLOURS)]
        ax.plot([x0, x1], [y0, y1], color=c, linewidth=2.5, solid_capstyle="round")
        if styles[i] != styles[i - 1]:
            ax.plot(x0, y0, marker="*", color="k", markersize=9)


def draw(grid, cells, styles, goal, title, path, belief=None, start=None, style_names=STYLE_NAMES):
    panels = [("true map", np.asarray(grid))] + ([("belief at end", np.asarray(belief))]
                                                  if belief is not None else [])
    fig, axes = plt.subplots(1, len(panels), figsize=(5.2 * len(panels) + 1.6, 5.4), squeeze=False)
    for ax, (name, g) in zip(axes[0], panels):
        _draw_grid(ax, g)
        _draw_path(ax, cells, styles)
        if start is None and cells:
            start = cells[0]
        if start is not None:
            ax.plot(*start, marker="o", color="k", markersize=8, markerfacecolor="w")
        ax.plot(*goal, marker="X", color="k", markersize=10)
        ax.set_title(name, fontsize=9)
    used = sorted(set(int(c) for g in (p[1] for p in panels) for c in np.unique(g)))
    handles = [Patch(color=CODE_COLOURS[c], label=CODE_NAMES[c]) for c in used]
    handles += [plt.Line2D([], [], color=STYLE_COLOURS[i], lw=2.5, label=n)
                for i, n in enumerate(style_names)]
    handles += [plt.Line2D([], [], color="k", marker="*", lw=0, label="style switch")]
    fig.legend(handles=handles, loc="center right", fontsize=7, frameon=False)
    fig.suptitle(title, fontsize=8)
    fig.tight_layout(rect=(0, 0, 0.84, 1))
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    """python -m ml.render : the 3 hand-made maps and 4 random maps with the expert's plan."""
    from .expert import solve
    from .styles import SpeedTable
    from .terrain import DEFAULT_PARAMS, OOD_PARAMS, hand_made_cases, make_map
    table = SpeedTable.load()
    out = Path(__file__).with_name("reports") / "maps"
    cases = [(c["name"], c["grid"], c["start"], c["goal"], c["expect"]) for c in hand_made_cases()]
    for i in range(3):
        g, s, goal, _ = make_map(np.random.default_rng(20_000 + i), DEFAULT_PARAMS)
        cases.append((f"random_test_{i}", g, s, goal, "test map"))
    g, s, goal, _ = make_map(np.random.default_rng(30_000), OOD_PARAMS)
    cases.append(("random_ood_0", g, s, goal, "OOD map"))
    for name, g, s, goal, expect in cases:
        _, cells, styles, cost = solve(g, s, goal, table)
        n_sw = sum(a != b for a, b in zip(styles, styles[1:]))
        draw(g, cells, styles, goal, f"{name}: expert, expected cost {cost:.0f} s, {n_sw} switches\n"
             f"({expect}; speed table {table.status()})", out / f"{name}.png", start=s)
        print(name, f"cost {cost:.1f} s, switches {n_sw}, styles used",
              sorted({STYLE_NAMES[k] for k in styles[1:]}))


if __name__ == "__main__":
    main()
