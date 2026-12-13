"""Offline checks for the office captures, including interrupted flights."""

import argparse
import base64
import csv
import gzip
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation

from scripts.office_sensors import hits

from .office import OFFSET, Office, raster


def inspect(folder):
    name = json.loads((folder / "manifest.json").read_text())["agent"]
    with (folder / "trajectory.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    xyz = np.array([[float(r[k]) for k in "xyz"] for r in rows])
    jumps = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    world = Office()
    targets = [
        (p, json.loads(row["target"]))
        for p, row in zip(xyz[-150:], rows[-150:], strict=True)
        if row["target"] != "null"
    ]
    result = {
        "agent": name,
        "frames": len(rows),
        "min_z_m": float(xyz[:, 2].min()),
        "max_step_m": float(jumps.max(initial=0)),
        "first_jump": next((int(i + 1) for i in np.flatnonzero(jumps > 0.8)), None),
        "end_commands": len(targets),
        "blocked_end_segments": sum(
            int(world.blocked(p, np.array(t[:3]) + OFFSET)) for p, t in targets
        ),
    }
    if name not in ("TARE", "EPIC"):
        return result
    # A discrepancy threshold allows for grid quantization. Exclude boundary walls.
    dist = distance_transform_edt(~raster()) / 10
    kept = raw = bad = rejected = 0
    with gzip.open(folder / "sensors.jsonl.gz", "rt") as stream:
        for i, line in enumerate(stream):
            if i % 10:
                continue
            (_, p, q), nx, ny, x0, dx, y0, dy, encoded = json.loads(line)[7:]
            r = np.frombuffer(base64.b64decode(encoded), "<f4").reshape(ny, nx)
            maximum = 12 if name == "TARE" else 21.9
            mask = np.isfinite(r) & (r > 0.45) & (r < maximum)
            u, v = np.meshgrid(x0 + dx * np.arange(nx), y0 + dy * np.arange(ny))
            dirs = np.stack(
                [np.cos(u) * np.cos(v), np.sin(u) * np.cos(v), np.sin(v)], -1
            )
            local = dirs[mask] * r[mask, None] + [0.12, 0.03, 0.322]
            xyz = p + Rotation.from_quat(q).apply(local)
            x, y, z = xyz.T
            ok = (
                (x > 0.3)
                & (x < 59.7)
                & (y > 0.3)
                & (y < 46.7)
                & (z > 0.12)
                & (z < 2.85)
            )
            ok &= ~(
                (abs(local[:, 2] - 0.295) < 0.025)
                & (np.linalg.norm(local[:, :2], axis=1) < 0.45)
            )
            discrepancy = (
                dist[(y[ok] * 10).astype(int), (x[ok] * 10).astype(int)] > 0.25
            )
            support = hits(r, maximum)[mask][ok]
            raw += len(discrepancy)
            kept += int(support.sum())
            bad += int(discrepancy.sum())
            rejected += int((discrepancy & ~support).sum())
    result.update(
        sampled_returns=raw,
        retained=kept,
        off_wall_before=bad,
        off_wall_after=bad - rejected,
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    for folder in parser.parse_args().folders:
        print(json.dumps(inspect(folder)))
