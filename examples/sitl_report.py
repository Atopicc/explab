"""Plot the actual Gazebo trajectories. Each panel has its own map and run."""

import argparse
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from .report import save_csv


def report(out):
    paths = sorted(out.glob("*/summary.json"))
    if not paths:
        raise ValueError("no successful runs")
    fig, axes = plt.subplots(
        (len(paths) + 2) // 3,
        3,
        figsize=(12, 3.65 * ((len(paths) + 2) // 3)),
        squeeze=False,
    )
    rows = []
    for ax in axes.flat:
        ax.axis("off")
    for ax, path in zip(axes.flat, paths):
        m = json.loads(path.read_text())
        manifest = json.loads((path.parent / "manifest.json").read_text())
        data = np.genfromtxt(path.parent / "trajectory.csv", delimiter=",", names=True)
        if (
            len(data) != m["steps"] + 1
            or np.any(np.diff(data["seconds"]) <= 0)
            or not m["coverage"] > m["initial"]
        ):
            raise ValueError(f"incomplete episode or no gain in {path}")
        rows.append(
            {
                k: m[k]
                for k in (
                    "agent",
                    "world",
                    "seconds",
                    "steps",
                    "distance",
                    "initial",
                    "coverage",
                    "max_skew_ms",
                )
            }
        )
        ax.axis("on")
        width, height, _ = manifest.get("size", [6, 4, 3])
        x, y = data["x"], data["y"]
        boxes = np.array(manifest["boxes"])[:-6]
        if height > width:
            # Keep the long café axis horizontal and preserve handedness.
            x, y = y, width - x
            boxes = boxes.copy()
            boxes[:, :, 0], boxes[:, :, 1] = (
                boxes[:, :, 1].copy(),
                width - boxes[:, ::-1, 0],
            )
            width, height = height, width
        ax.set(xlim=(0, width), ylim=(0, height), aspect="equal", xticks=[], yticks=[])
        ax.set_facecolor("#f2f5f7")
        for lo, hi in boxes:
            if not lo[2] <= 1.5 < hi[2]:
                continue
            ax.add_patch(
                Rectangle(
                    lo[:2],
                    *(hi - lo)[:2],
                    facecolor="#a8b8c6",
                    edgecolor="#869bac",
                    lw=0.5,
                )
            )
        ax.plot(x, y, lw=2, color="#11618d")
        for i, c in [(0, "#10926f"), (-1, "#d85a31")]:
            ax.scatter(x[i], y[i], s=48, c=c, edgecolor="white", zorder=5)
        ax.set_title(m["agent"], loc="left", fontweight="bold")
        ax.set_title(
            m["world"].replace("_", " "), loc="right", fontsize=10, color="#496071"
        )
        ax.set_xlabel(
            f"{m['distance']:.2f} m traveled    •    Coverage {m['initial']:.1%} → {m['coverage']:.1%}"
        )
    fig.suptitle(
        "PX4 SITL    /    Gazebo X500 exploration",
        fontsize=18,
        fontweight="bold",
        x=0.04,
        ha="left",
    )
    fig.text(
        0.04,
        0.02,
        "Floor plans    •    Green start, orange finish    •    Gray shows obstacles at 1.5 m height    •    Single runs, different layouts",
        fontsize=10,
    )
    fig.tight_layout(rect=(0.025, 0.05, 0.98, 0.94), h_pad=2)
    fig.savefig(out / "overview.png", dpi=150)
    plt.close(fig)
    save_csv(out / "episodes.csv", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    report(parser.parse_args().out)
