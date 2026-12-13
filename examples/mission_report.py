"""Recompute office mission metrics from sensor packets and recorded positions."""

import argparse
import csv
import gzip
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .native_sitl import NAMES
from .office import START, Office, raster
from .office_mission import Coverage
from .report import save_csv


def measure(path, world):
    meta = json.loads((path / "manifest.json").read_text())
    result = path / "mission.json"
    if (
        not meta.get("mission")
        or not (path / "summary.json").is_file()
        or not result.is_file()
    ):
        raise ValueError(f"incomplete office mission in {path}")
    original = json.loads(result.read_text())
    if (
        original != json.loads((path / "summary.json").read_text())
        or original["agent"] != meta["agent"]
    ):
        raise ValueError(f"inconsistent mission summary in {path}")
    stop = original["stop"]
    cov = Coverage()
    pts = []
    times = []
    counts = []
    skew = 0
    with (
        (path / "trajectory.csv").open() as traj,
        gzip.open(path / "sensors.jsonl.gz", "rt") as sensors,
    ):
        for row, line in zip(csv.DictReader(traj), sensors, strict=True):
            packet = json.loads(line)
            if int(row["stamp_ns"]) != packet[0]:
                raise ValueError("sensor and trajectory timestamps differ")
            skew = max(skew, abs(packet[1] - packet[0]))
            p = np.array(packet[2])
            np.testing.assert_allclose(p, [float(row[k]) for k in "xyz"])
            if world.blocked(pts[-1] if pts else START, p):
                raise ValueError("unsafe segment")
            pts.append(p)
            times.append(packet[0])
            counts.append(cov.update(packet))
            if "covered_cells" in row and int(row["covered_cells"]) != counts[-1]:
                raise ValueError("coverage mismatch")
    if not pts or len(pts) != original["steps"] + 1:
        raise ValueError("unexpected sample count")
    pts = np.array(pts)
    t = (np.array(times) - times[0]) * 1e-9
    if np.any(np.diff(t) <= 0) or skew > 75000000:
        raise ValueError("timing error")
    lengths = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    pct = 100 * np.array(counts) / cov.total
    if counts[-1] != original["covered_cells"] or cov.total != original["total_cells"]:
        raise ValueError("inconsistent final area")
    if (stop == "covered") != (counts[-1] == cov.total):
        raise ValueError("inconsistent full-coverage claim")
    if stop == "stationary" and (
        len(pts) < 150 or np.ptp(pts[-150:, :2], axis=0).max() >= 0.5
    ):
        raise ValueError("stationary stop without a sustained pause")
    if stop == "horizon" and original["steps"] != meta["steps"]:
        raise ValueError("premature horizon stop")
    metrics = {
        "agent": meta["agent"],
        "stop": stop,
        "coverage_pct": pct[-1],
        "area_m2": counts[-1] / 100,
        "seconds": t[-1],
        "path_m": lengths[-1],
        "max_skew_ms": skew / 1e6,
        "frames": len(t),
        "ros": meta.get("ros", "1"),
        "covered_cells": counts[-1],
        "reachable_cells": cov.total,
        "time_to_95_s": float(t[np.searchsorted(pct, 95.0)]) if pct[-1] >= 95.0 else "",
        "time_to_full_s": float(t[-1]) if counts[-1] == cov.total else "",
    }
    for k in ("coverage_pct", "path_m", "seconds"):
        np.testing.assert_allclose(metrics[k], original[k])
    return metrics, pts, cov, t, pct, lengths


def report(out, paths):
    out.mkdir(exist_ok=True, parents=True)
    names = [json.loads((p / "manifest.json").read_text())["agent"] for p in paths]
    if sorted(names) != sorted(NAMES):
        raise ValueError("expected one capture from each of the five planners")
    w = Office()
    fig, axes = plt.subplots(2, 3, figsize=(15, 8), layout="constrained")
    fig.suptitle(
        "Willow Garage    /    Reachable floor visibility and measured trajectories",
        fontsize=16,
        weight="bold",
        color="#23354c",
    )
    curve = axes[-1, -1]
    records = []
    tracks = []
    grid = raster()
    for ax, path in zip(axes.flat, paths):
        m, pts, c, t, pct, lengths = measure(path, w)
        records.append(m)
        tracks.append((t, pct, lengths))
        name = m["agent"]
        img = np.full((*grid.shape, 3), 245, np.uint8)
        img[c.mask] = [211, 219, 230]
        img[c.mask & c.seen] = [90, 195, 177]
        img[grid] = [43, 56, 74]
        ax.imshow(img, origin="lower", extent=[0, 60, 0, 47], interpolation="nearest")
        ax.plot(*pts[:, :2].T, color="#953832", lw=1.5)
        ax.scatter(*pts[0, :2], c="black", s=18)
        ax.scatter(*pts[-1, :2], c="#953832", s=25)
        ax.set_title(
            f"{name}   {pct[-1]:.2f}%   /   {t[-1]:.1f} s   /   {lengths[-1]:.1f} m",
            loc="left",
            fontsize=11,
            weight="bold",
            color="#23354c",
        )
        ax.set_xlabel("East (m)    /    " + m["stop"].replace("_", " "))
        ax.set_ylabel("North (m)")
        curve.plot(t, pct, label=name, lw=1.9)
    common = min(t[-1] for t, _, _ in tracks)
    for m, (t, pct, lengths) in zip(records, tracks, strict=True):
        idx = np.searchsorted(t, common, side="right") - 1
        m.update(
            common_s=common, common_coverage_pct=pct[idx], common_path_m=lengths[idx]
        )
    curve.axvline(common, color="#435470", ls="--", lw=1)
    curve.legend(loc="lower right", fontsize=8)
    for panel in axes.flat:
        panel.spines[["top", "right"]].set_visible(False)
        panel.tick_params(labelsize=8, colors="#435470")
    curve.set(
        xlabel="Simulated seconds",
        ylabel="Observed reachable area (%)",
        title="Coverage over time",
    )
    curve.set_ylim(bottom=0)
    curve.grid(alpha=0.2)
    fig.savefig(out / "missions.png", dpi=150)
    plt.close(fig)
    save_csv(out / "comparison.csv", records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("paths", nargs=5, type=Path)
    args = parser.parse_args()
    report(args.out, args.paths)
