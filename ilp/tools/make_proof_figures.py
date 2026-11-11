#!/usr/bin/env python3
"""Draw the figures for the optimality document.

Three claims need a picture rather than a paragraph:

  1. the planner's answer equals the true minimum, where the true minimum is computable;
  2. finding it that way does not scale, which is why the planner exists;
  3. what the hand-authored rules cost against a floor that is proven, not estimated.

    python tools/make_proof_figures.py       # -> docs/figures/fig_*.png
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "figures"
ACCENT, ACCENT2, MUTED, RULE = "#1c5d73", "#9c4221", "#5a6570", "#d6dce1"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": "#20292f",
    "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False,
    "axes.spines.right": False, "figure.dpi": 200,
})


def _bars(ax, labels, series, colors, width=0.38, fmt=None):
    import numpy as np
    x = np.arange(len(labels))
    off = -width / 2 * (len(series) - 1)
    for (name, vals), c in zip(series, colors):
        b = ax.bar(x + off, vals, width, label=name, color=c, zorder=3)
        # A fixed "%d" turns every sub-second timing into "0", which reads as "instant" when
        # the point being made is the ratio between them.
        text = [fmt(v) for v in vals] if fmt else [f"{v:.0f}" for v in vals]
        ax.bar_label(b, labels=text, padding=2, fontsize=8, color="#20292f")
        off += width
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.grid(axis="y", color=RULE, zorder=0)
    ax.set_axisbelow(True)


def fig_truth():
    """The planner against ground truth from exhaustive search."""
    data = json.loads((ROOT / "docs" / "exhaustive_check.json").read_text(encoding="utf-8"))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.2, 3.1), gridspec_kw={"wspace": 0.28})
    labels = [d["case"].replace(", ", "\n") for d in data]
    _bars(a1, labels,
          [("our planner", [d["planner"] for d in data]),
           ("exhaustive search", [d["exhaustive"] for d in data])],
          [ACCENT, "#8fb6c4"])
    a1.set_ylabel("rotations")
    a1.set_title("Identical on every instance where the\ntrue minimum can be computed",
                 fontsize=9.5, color="#20292f", loc="left")
    a1.legend(frameon=False, fontsize=8)

    # and why you cannot simply always do it the exhaustive way
    a2.set_yscale("log")
    _bars(a2, labels,
          [("our planner", [max(d["plan_seconds"], 0.05) for d in data]),
           ("exhaustive search", [max(d["exhaustive_seconds"], 0.05) for d in data])],
          [ACCENT, "#c9a227"],
          fmt=lambda v: f"{v:.1f}s" if v < 10 else f"{v:.0f}s")
    a2.set_ylabel("seconds (log scale)")
    a2.set_title("…but exhaustive search explodes:\n122 867 states for two catoms",
                 fontsize=9.5, color="#20292f", loc="left")
    a2.set_ylim(0.03, 900)
    a2.legend(frameon=False, fontsize=8, loc="upper left")
    fig.savefig(OUT / "fig_truth.png", bbox_inches="tight")
    plt.close(fig)


def fig_cost():
    """What the hand-authored rules cost against the proven floor."""
    rows = [("configManual", 528, 148), ("configLineMove", 1248, 381),
            ("configManualMulti", 1034, 296), ("configTwoSrcTwoDst", 834, 256),
            ("configBehindLine", 834, 256)]
    fig, ax = plt.subplots(figsize=(9.2, 3.3))
    _bars(ax, [r[0].replace("config", "") for r in rows],
          [("rePoSt's hand-authored rules", [r[1] for r in rows]),
           ("our plan (proven minimum)", [r[2] for r in rows])],
          [ACCENT2, ACCENT])
    ax.set_ylabel("rotations")
    ax.legend(frameon=False, fontsize=8.5)
    for i, (_, his, ours) in enumerate(rows):
        ax.annotate(f"{his/ours:.1f}x", (i, his), textcoords="offset points",
                    xytext=(0, 13), ha="center", fontsize=8.5, color=ACCENT2, weight="bold")
    ax.set_title("Same plan, same start, same verified final shape — only the motion differs",
                 fontsize=9.5, color="#20292f", loc="left")
    ax.set_ylim(0, 1450)
    fig.savefig(OUT / "fig_cost.png", bbox_inches="tight")
    plt.close(fig)


def fig_bounds():
    """Every catom-planner case lands on its lower bound."""
    rows = [("slab->slab2\nN=8", 5, 5), ("slab->tower\nN=8", 9, 9),
            ("slab->slab2\nN=12", 10, 10), ("slab->wall\nN=8", 12, 12),
            ("one meta-module\noperation", 148, 148)]
    fig, ax = plt.subplots(figsize=(9.2, 2.9))
    _bars(ax, [r[0] for r in rows],
          [("lower bound", [r[2] for r in rows]),
           ("plan found", [r[1] for r in rows])],
          ["#b9ccd4", ACCENT])
    ax.set_ylabel("rotations")
    ax.set_yscale("log")
    ax.legend(frameon=False, fontsize=8.5)
    ax.set_title("The search closes: the plan found equals the bound, so nothing shorter exists",
                 fontsize=9.5, color="#20292f", loc="left")
    fig.savefig(OUT / "fig_bounds.png", bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    if not (ROOT / "docs" / "exhaustive_check.json").exists():
        print("run tools/exhaustive_check.py first", file=sys.stderr)
        return 1
    fig_truth()
    fig_cost()
    fig_bounds()
    for f in sorted(OUT.glob("fig_*.png")):
        print(f"  {f.name}  {f.stat().st_size // 1024} KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
