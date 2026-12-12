"""Build comparable charts from recorded experiments. Run from repository root."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def read(path):
    with path.open() as f:
        return list(csv.DictReader(line for line in f if not line.startswith("#")))


def results(root):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    colors = ["#136B82", "#A24F22", "#42643A", "#57506E"]
    summary = {}
    for idx, agent in enumerate(("Cloud", "Frontier")):
        series = [
            [
                float(row["reachable_free_coverage"]) * 100
                for row in read(root / "bench" / f"{agent}{seed}" / "steps.csv")
            ]
            for seed in range(3)
        ]
        mean = np.mean(series, axis=0)
        axes[0, 0].plot(
            np.arange(len(mean)) * 0.2, mean, label=agent, color=colors[idx]
        )
        summary[agent] = float(mean[-1])
    axes[0, 0].set(
        title="Traditional controllers · seeds 0–2",
        xlabel="Simulation time (s)",
        ylabel="Mean reachable free coverage (%)",
        ylim=(0, 105),
    )
    axes[0, 0].legend(frameon=False)
    for idx, backend in enumerate(("cpu", "gpu")):
        monitor = read(root / f"masked-{backend}" / "episodes.monitor.csv")
        y = np.array([float(row["r"]) for row in monitor])
        assert np.isfinite(y).all()
        window = 10
        axes[0, 1].plot(
            np.arange(window, len(y) + 1),
            np.convolve(y, np.ones(window) / window, mode="valid"),
            label=backend.upper() + " geometry",
            color=colors[idx],
        )
    axes[0, 1].set(
        title="Masked PPO training · 20,000 transitions",
        xlabel="Completed episodes",
        ylabel="Mean return over 10 episodes",
    )
    axes[0, 1].legend(frameon=False)
    for i, (backend, actor, label) in enumerate(
        [
            ("cpu", "policy", "CPU policy"),
            ("gpu", "policy", "GPU policy"),
            ("cpu", "random", "Random"),
            ("cpu", "greedy", "Greedy"),
        ]
    ):
        rows = [
            r
            for r in read(root / f"heldout-{backend}" / "episodes.csv")
            if r["agent"] == actor
        ]
        coverage = np.mean([float(r["reachable_free_coverage"]) for r in rows]) * 100
        collisions = sum(int(r["collisions"]) for r in rows)
        summary[label] = {"mean_pct": float(coverage), "collisions": collisions}
        axes[1, 0].bar(label, coverage, color=colors[i])
        axes[1, 0].text(
            i,
            coverage + 2,
            f"{coverage:.1f}%\n{collisions}/3 collisions",
            ha="center",
            size=9,
        )
    axes[1, 0].set(
        title="Held-out runs · seeds 300–302",
        ylabel="Mean final coverage (%)",
        ylim=(0, 120),
    )
    for idx, backend in enumerate(("cpu", "gpu")):
        row = json.loads((root / "final-gpu" / backend / "32.json").read_text())
        values = [row["without_evaluator_sps"], row["transitions_s"]]
        summary[backend] = values
        x = np.arange(2) + 0.34 * (idx - 0.5)
        axes[1, 1].bar(x, values, width=0.33, color=colors[idx], label=backend.upper())
        for j, v in zip(x, values):
            axes[1, 1].text(j, v + 120, f"{v:,.0f}", ha="center")
    axes[1, 1].set(
        title="32 environments · 153 rays each",
        ylabel="Transitions per second",
        ylim=(0, 9000),
    )
    axes[1, 1].set_xticks([0, 1], ["Simulation + graph", "With evaluator"])
    axes[1, 1].legend(frameon=False)
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=0.18)
        ax.set_axisbelow(True)
    fig.savefig(root / "overview.png", dpi=150)
    (root / "metrics.json").write_text(json.dumps(summary, indent=2))
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    results(p.parse_args().root)
