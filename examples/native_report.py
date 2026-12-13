"""Verify each recorded sensor frame and replay the PX4 tracking adapter offline."""

import argparse
import base64
import csv
import gzip
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from explab_framework.metrics import traverse
from explab_framework.sitl import observe

from .native_sitl import NAMES, DepthBrake, Rescan, follow, wall_guard
from .office import Office, raster
from .report import save_csv


def verify(path, w):
    m = json.loads((path / "summary.json").read_text())
    name = m["agent"]
    manifest = json.loads((path / "manifest.json").read_text())
    if name != manifest["agent"]:
        raise ValueError("agent mismatch")
    slide = manifest.get("slide", False)
    guard = manifest.get("wall_guard")
    rescan = (
        Rescan(retreat=manifest.get("retreat", False))
        if manifest.get("rescan")
        else None
    )
    brake = DepthBrake() if manifest.get("depth_brake") else None
    with (path / "trajectory.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    log = (path / "launch.log").read_text(errors="replace")
    for source in ("launch.log", "traj.log"):
        if (path / source).exists():
            text = (path / source).read_text(errors="replace")
            if any(
                msg in text
                for msg in (
                    "process has died",
                    "Aborted (Signal",
                    "Segmentation fault",
                    "terminate called after throwing",
                )
            ):
                raise ValueError(f"planner process died in {source}")
    m["ros_error_lines"] = sum("[ERROR]" in line for line in log.splitlines())
    m["max_pose_skew_ms"] = 0.0
    if len(rows) != m["steps"] + 1:
        raise ValueError("incomplete trajectory")
    previous = 0
    seen = set()
    positions = []
    with gzip.open(path / "sensors.jsonl.gz", "rt") as f:
        for i, (row, line) in enumerate(zip(rows, f, strict=True)):
            packet = json.loads(line)
            if packet[0] != int(row["stamp_ns"]) or packet[0] <= previous:
                raise ValueError("bad timestamp")
            previous = packet[0]
            data = np.frombuffer(
                base64.b64decode(
                    packet[7] if len(packet) == 9 else packet[-1], validate=True
                ),
                "<f4",
            )
            expected = 360 * 32 if name in ("TARE", "EPIC") else 160 * 120
            if data.size != expected or not np.any(np.isfinite(data) & (data > 0)):
                raise ValueError("bad sensor")
            obs = observe(packet[:7])
            m["max_pose_skew_ms"] = max(
                m["max_pose_skew_ms"], abs(packet[0] - packet[1]) / 1e6
            )
            x, y, z, r = packet[3]
            yaw = np.arctan2(2 * (r * z + x * y), 1 - 2 * (y * y + z * z))
            np.testing.assert_allclose(yaw, float(row["yaw"]), atol=1e-7)
            p = obs.state.pose.position_m
            np.testing.assert_allclose(p, [float(row[k]) for k in "xyz"])
            if w.blocked(positions[-1] if positions else p, p):
                raise ValueError("insufficient clearance")
            positions.append(p)
            scan = obs.scan
            v = scan.valid
            seen.update(traverse(scan.origins[v], scan.directions[v], scan.ranges_m[v]))
            if len(seen) != int(row["seen"]):
                raise ValueError("voxel count mismatch")
            expected = (
                follow(json.loads(row["target"]), p, yaw, name == "TARE")
                if i < m["steps"]
                else np.zeros(4)
            )
            if brake:
                expected = brake.apply(obs, expected)
            if guard and i < m["steps"]:
                if rescan:
                    expected = rescan.apply(packet, expected)
                expected = wall_guard(
                    packet, expected, slide, manifest.get("guard_margin", 0.55)
                )
            np.testing.assert_allclose(
                expected, [float(row[k]) for k in ("vx", "vy", "vz", "rate")], atol=1e-7
            )
    positions = np.array(positions)
    distance = np.linalg.norm(np.diff(positions, axis=0), axis=1).sum()
    np.testing.assert_allclose(distance, m["path_m"])
    np.testing.assert_allclose(
        np.linalg.norm(positions[:, :2] - positions[0, :2], axis=1).max(), m["max_xy_m"]
    )
    if len(seen) != m["observed_voxels"]:
        raise ValueError("summary mismatch")
    return m, positions


def report(out, paths):
    out.mkdir(parents=True, exist_ok=True)
    w = Office()
    grid = raster()
    fig, (whole, zoom) = plt.subplots(1, 2, figsize=(13, 6))
    for ax in (whole, zoom):
        ax.imshow(
            grid,
            extent=(0, 60, 0, 47),
            origin="lower",
            cmap="Greys",
            vmin=0,
            vmax=1.45,
            interpolation="nearest",
        )
        ax.set_xlabel("East (m)")
        ax.set_ylabel("North (m)")
    whole.set_title("Willow Garage  /  60 × 47 m enclosure", loc="left")
    zoom.set_title("Measured X500 trajectories", loc="left")
    results = []
    tracks = []
    for path in paths:
        m, xyz = verify(path, w)
        results.append(m)
        tracks.append(xyz)
        color = ["#2073ad", "#db5400", "#18764c", "#8747ae", "#ac1a4f"][
            NAMES.index(m["agent"])
        ]
        for ax in (whole, zoom):
            ax.plot(*xyz[:, :2].T, color=color, label=m["agent"], lw=2)
            ax.scatter(*xyz[-1, :2], color=color, s=28)
    xy = np.vstack(tracks)[:, :2]
    low = xy.min(0) - 1
    high = xy.max(0) + 1
    whole.add_patch(
        plt.Rectangle(low, *(high - low), fill=False, color="#328e99", lw=1.5)
    )
    zoom.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]))
    zoom.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=5, fontsize=8)
    fig.suptitle("EXPLAB    /    PX4 Gazebo SITL", fontweight="bold", fontsize=17)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(out / "office.png", dpi=160, bbox_inches="tight")
    save_csv(out / "verified.csv", results)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("runs", type=Path, nargs="+")
    a = p.parse_args()
    report(a.out, a.runs)
