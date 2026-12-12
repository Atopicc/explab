"""Offline, sparse geometric coverage estimate for the research ROS traces."""

import argparse
import csv
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from explab_framework.metrics import Evaluator
from explab_framework.research import camera, lidar, raycast, rooms


def score(out):
    m = json.loads((out / "manifest.json").read_text())
    if (
        m["agent"] not in ("TARE", "FALCON")
        or m["scale"] != [4, 4, 1]
        or m["world"] != "two_rooms"
    ):
        raise ValueError("unsupported experiment")
    w = rooms(m["seed"])
    with np.load(out / "trace.npz") as z:
        poses = z["poses"]
        actions = z["actions"]
    if (
        poses.ndim != 2
        or poses.shape[1] != 13
        or len(poses) < 2
        or not np.isfinite(poses).all()
        or np.any(np.diff(poses[:, 0]) <= 0)
    ):
        raise ValueError("bad pose trace")
    if (
        actions.ndim != 2
        or actions.shape[1] != 4
        or not len(actions)
        or not np.isfinite(actions).all()
    ):
        raise ValueError("bad outputs")
    ground = m["agent"] == "TARE"
    dirs = (
        lidar()[::5]
        if ground
        else camera().reshape(120, 160, 3)[::4, ::4].reshape(-1, 3)
    )
    limit = 12 if ground else 5
    last = poses[0, 1:4]
    ev = Evaluator(SimpleNamespace(w=w, p=last))
    rows = []
    distance = 0.0
    flagged = 0
    for i, row in enumerate(poses):
        p = row[1:4]
        distance += float(np.linalg.norm(p - last))
        flagged += int(w.blocked(last, p))
        last = p
        if i % 5 == 0 or i == len(poses) - 1:
            d = dirs @ row[4:].reshape(3, 3).T
            r, _, valid = raycast(w.mesh, p, d, limit)
            coverage = ev.update(
                SimpleNamespace(
                    origins=np.broadcast_to(p, d.shape),
                    directions=d,
                    max_range=limit,
                    ranges_m=r,
                    valid=valid,
                )
            )
            rows.append([row[0], *p, distance, coverage])
    with (out / "steps.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["time_s", "x", "y", "z", "distance_m", "sparse_reachable_fraction"]
        )
        writer.writerows(rows)
    summary = dict(
        **m,
        frames=len(poses),
        outputs=len(actions),
        target_voxels=len(ev.target),
        initial=rows[0][-1],
        sparse_reachable_fraction=coverage,
        distance_m=distance,
        flagged_segments=flagged,
    )
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print(summary)
    return summary


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    score(p.parse_args().out)
