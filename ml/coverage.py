"""Coverage report of the demonstrations: does the data show every decision often enough?

    python -m ml.coverage --stage 1 --split train

Decision cells
    A. terrain of the next cell (6) x style chosen (4): which style the expert uses where
    B. previous style (4) x new style (4): keeping and switching styles
Spec: every cell the expert uses at all should have >= MIN_PER_CELL samples; cells with 0 are
listed as "never chosen by the expert" (e.g. fast on rough), not as gaps in the data.
Outputs ml/reports/coverage_stage<k>_<split>.png and .md
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .collect import DATA  # noqa: E402
from .render import STYLE_NAMES  # noqa: E402
from .styles import TERRAIN_NAMES  # noqa: E402

MIN_PER_CELL = 20
REPORTS = Path(__file__).with_name("reports")


def count_cells(d):
    a = np.zeros((6, 4), int)
    np.add.at(a, (d["terrain_next"].astype(int), d["new_style"].astype(int)), 1)
    b = np.zeros((4, 4), int)
    np.add.at(b, (d["prev_style"].astype(int), d["new_style"].astype(int)), 1)
    return a, b


def plot(a, b, title, path):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    for ax, m, yl, xl, ylab in ((axes[0], a, TERRAIN_NAMES, STYLE_NAMES, "terrain of next cell"),
                                (axes[1], b, STYLE_NAMES, STYLE_NAMES, "previous style")):
        ax.imshow(np.log10(m + 1), cmap="Blues")
        for (i, j), v in np.ndenumerate(m):
            ax.text(j, i, str(v), ha="center", va="center", fontsize=8,
                    color="white" if v > m.max() / 3 else "black")
        ax.set_xticks(range(len(xl)), xl, fontsize=8)
        ax.set_yticks(range(len(yl)), yl, fontsize=8)
        ax.set_xlabel("style chosen by the expert", fontsize=8)
        ax.set_ylabel(ylab, fontsize=8)
    fig.suptitle(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def report(stage, split):
    d = np.load(DATA / f"stage{stage}" / f"demos_{split}.npz")
    a, b = count_cells(d)
    n = len(d["action"])
    sw = int(b.sum() - np.trace(b))
    REPORTS.mkdir(exist_ok=True)
    name = f"coverage_stage{stage}_{split}"
    plot(a, b, f"Stage {stage} {split}: {n} samples from {len(np.unique(d['map_id']))} maps, "
         f"{sw} style switches ({100 * sw / n:.1f} %)", REPORTS / f"{name}.png")
    thin = [(TERRAIN_NAMES[i], STYLE_NAMES[j], int(a[i, j])) for i, j in zip(*np.nonzero(a))
            if a[i, j] < MIN_PER_CELL]
    thin_b = [(STYLE_NAMES[i], STYLE_NAMES[j], int(b[i, j])) for i, j in zip(*np.nonzero(b))
              if b[i, j] < MIN_PER_CELL]
    never = [(TERRAIN_NAMES[i], STYLE_NAMES[j]) for i, j in zip(*np.nonzero(a == 0))]
    lines = [f"### Coverage, stage {stage}, {split}", "",
             f"{n} samples, {sw} style switches ({100 * sw / n:.1f} % of steps). "
             f"Heat maps: `ml/reports/{name}.png`.", "",
             "Samples per terrain of the next cell (rows) and style chosen (columns):", "",
             "| terrain | " + " | ".join(STYLE_NAMES) + " | total |",
             "|---|" + "---|" * (len(STYLE_NAMES) + 1)]
    for i, t in enumerate(TERRAIN_NAMES):
        lines.append(f"| {t} | " + " | ".join(str(v) for v in a[i]) + f" | {a[i].sum()} |")
    lines += ["", "Style transitions (rows previous, columns new):", "",
              "| from \\ to | " + " | ".join(STYLE_NAMES) + " |",
              "|---|" + "---|" * len(STYLE_NAMES)]
    for i, s in enumerate(STYLE_NAMES):
        lines.append(f"| {s} | " + " | ".join(str(v) for v in b[i]) + " |")
    lines += ["", f"Used cells below {MIN_PER_CELL} samples: "
              + (", ".join(f"{t}/{s} ({v})" for t, s, v in thin) or "none")
              + "; transitions below: " + (", ".join(f"{p}->{q} ({v})" for p, q, v in thin_b) or "none"),
              "", "Never chosen by the expert (cost model makes them dominated): "
              + (", ".join(f"{s} on {t}" for t, s in never) or "none"), ""]
    md = "\n".join(lines)
    (REPORTS / f"{name}.md").write_text(md)
    print(md)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--stage", type=int, default=1)
    p.add_argument("--split", default="train")
    a = p.parse_args()
    report(a.stage, a.split)


if __name__ == "__main__":
    main()
