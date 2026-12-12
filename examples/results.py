"""Summarize the reference runs. Run from the checkout root."""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def read(file):
    with Path(file).open() as f:
        return list(csv.DictReader(f))


def main():
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.5), layout="constrained")
    colors = ["#21618c", "#00866b", "#cc6633", "#56468c"]
    for idx, (run, label) in enumerate(
        [("train1", "CPU geometry"), ("gpu-train", "CUDA geometry")]
    ):
        rows = read(f"runs/{run}/progress.csv")
        pairs = [
            (int(r["time/total_timesteps"]), float(r["train/loss"]))
            for r in rows
            if r["train/loss"]
        ]
        assert np.isfinite(pairs).all()
        axes[0].plot(*zip(*pairs), marker=".", label=label, color=colors[idx])
    axes[0].set(
        title="PPO loss as logged", xlabel="Training transitions", ylabel="Loss"
    )
    axes[0].legend(frameon=False)
    for idx, (folder, agent, label) in enumerate(
        [
            ("eval1", "policy", "CPU"),
            ("gpu-eval", "policy", "CUDA"),
            ("eval1", "random", "Random"),
            ("eval1", "greedy", "Greedy"),
        ]
    ):
        rows = [r for r in read(f"runs/{folder}/episodes.csv") if r["agent"] == agent]
        values = [float(r["reachable_free_coverage"]) * 100 for r in rows]
        print(label, np.mean(values), sum(r["collision"] == "True" for r in rows))
        axes[1].bar(label, np.mean(values), color=colors[idx])
        axes[1].text(idx, np.mean(values) + 2, f"{np.mean(values):.1f}%", ha="center")
    axes[1].set(
        title="Mean coverage on seeds 100–102",
        ylim=(0, 112),
        ylabel="Reachable free voxels (%)",
        xlabel="Greedy collided once in three runs",
    )
    for index, agent in enumerate(["Cloud", "Frontier"]):
        values = [
            [
                float(r["reachable_free_coverage"]) * 100
                for r in read(f"runs/verified/{agent}{i}/steps.csv")
            ]
            for i in range(3)
        ]
        axes[2].plot(
            np.arange(301) * 0.2, np.mean(values, 0), color=colors[index], label=agent
        )
    axes[2].set(
        title="Traditional baselines on seeds 0–2",
        xlabel="Simulation time (s)",
        ylabel="Mean coverage (%)",
        ylim=(0, 105),
    )
    axes[2].legend(frameon=False)
    for ax in axes:
        ax.spines[["right", "top"]].set_visible(False)
        ax.grid(axis="y", alpha=0.2)
        ax.set_axisbelow(True)
    fig.savefig("runs/results.png", dpi=150)


if __name__ == "__main__":
    main()
