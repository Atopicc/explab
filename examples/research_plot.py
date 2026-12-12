"""Plot comparable trajectories within each experiment family."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def draw(root, cpu=None):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    colors = ["#17647A", "#C45121", "#317A54"]

    def line(ax, folder, label, x, y, color):
        rows = np.genfromtxt(root / folder / "steps.csv", names=True, delimiter=",")
        ax.plot(
            rows[x] - rows[x][0], 100 * rows[y], label=label, color=color, linewidth=2
        )

    suite = cpu or (
        root / "cpu-four" if (root / "cpu-four").exists() else root / "frontier-final"
    )
    names = ["NearestFrontier", "UtilityFrontier", "Frontier"]
    if (suite / "NextView0").exists():
        names.append("NextView")
    for name, color in zip(names, colors + ["#7C4596"]):
        series = [
            np.genfromtxt(
                suite / f"{name}{s}" / "steps.csv",
                names=True,
                delimiter=",",
            )
            for s in range(3)
        ]
        coverage = np.array([r["reachable_free_coverage"] for r in series]) * 100
        t = series[0]["sim_s"]
        axes[0, 0].plot(t, coverage.mean(0), label=name, color=color, linewidth=2)
        axes[0, 0].fill_between(
            t, coverage.min(0), coverage.max(0), color=color, alpha=0.13
        )
    axes[0, 0].set(
        title="Matched CPU controllers · mean and range",
        xlabel="Simulated seconds",
        ylabel="Reachable voxels (%)",
    )
    for i, color in enumerate(colors):
        line(
            axes[0, 1],
            f"ariadne-{i + 1}",
            f"Map {i + 1}",
            "distance_m",
            "free_fraction",
            color,
        )
        for ax, agent in zip(axes[1], ["tare", "falcon"]):
            folder = f"{agent}-{i}"
            if (root / f"{agent}-fixed-{i}" / "summary.json").exists():
                folder = f"{agent}-fixed-{i}"
            if not i and not (root / folder / "summary.json").exists():
                folder = "tare" if agent == "tare" else "falcon-retry-0"
            label = f"Seed {i}" + (" (retry)" if "retry" in folder else "")
            line(ax, folder, label, "time_s", "sparse_reachable_fraction", color)
    axes[0, 1].set(
        title="ARiADNE · native 2D maps", xlabel="Distance (m)", ylabel="Free cells (%)"
    )
    for ax, title in zip(
        axes[1], ["TARE · simulated ground LiDAR", "FALCON · simulated depth camera"]
    ):
        ax.set(
            title=title,
            xlabel="Seconds since first sensor sample",
            ylabel="Sparse visibility estimate (%)",
        )
    for ax in axes.flat:
        ax.set_ylim(0, 105)
        ax.grid(axis="y", alpha=0.2)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(loc="lower right", frameon=False, fontsize=9)
    fig.savefig(root / "comparison.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--cpu", type=Path)
    args = p.parse_args()
    draw(args.root, args.cpu)
