"""Build a standalone interactive replay from verified office recordings."""

import argparse
import csv
import gzip
import json
from pathlib import Path

import numpy as np

from .office import raster
from .office_mission import Coverage, beams


def capture(folder):
    summary = json.loads((folder / "summary.json").read_text())
    if summary["agent"] != folder.name or not summary["steps"]:
        raise ValueError(f"Invalid planner recording in {folder}")
    cov = Coverage()
    previous = np.zeros_like(cov.mask)
    frames = []
    with (
        gzip.open(folder / "sensors.jsonl.gz", "rt") as sensors,
        (folder / "trajectory.csv").open() as poses,
    ):
        for line, row in zip(sensors, csv.DictReader(poses), strict=True):
            packet = json.loads(line)
            if not frames:
                start = packet[0]
            count = cov.update(packet)
            if int(row["stamp_ns"]) != packet[0] or count != int(row["covered_cells"]):
                raise ValueError(f"Frame mismatch in {folder}")
            new = np.flatnonzero(cov.seen & cov.mask & ~previous)
            previous[:] = cov.seen
            origin, dirs, lengths = beams(packet)
            stride = max(1, len(lengths) // 60)
            hits = origin + dirs[::stride] * np.minimum(lengths[::stride, None], 8)
            frames.append(
                [
                    round((packet[0] - start) * 1e-9, 4),
                    *[round(float(row[k]), 4) for k in ("x", "y", "yaw", "distance")],
                    count,
                    new.tolist(),
                    np.round(10 * hits).astype(int).ravel().tolist(),
                ]
            )
    if (
        len(frames) != summary["steps"] + 1
        or frames[-1][5] != summary["covered_cells"]
        or abs(frames[-1][4] - summary["path_m"]) > 0.001
    ):
        raise ValueError(f"Incomplete trajectory in {folder}")
    return {
        "name": summary["agent"],
        "stop": summary["stop"].replace("_", " "),
        "frames": frames,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "root", type=Path, nargs="?", default=Path("runs/jazzy-comparison")
    )
    args = parser.parse_args()
    cov = Coverage()
    grid = np.where(raster(), 2, cov.mask.astype(int))
    runs = []
    for name in ("TARE", "FUEL", "FAEP", "FALCON", "EPIC"):
        runs.append(capture(args.root / name))
        print(name, len(runs[-1]["frames"]), flush=True)
    data = json.dumps(
        {"grid": "".join(map(str, grid.ravel())), "total": cov.total, "runs": runs},
        separators=(",", ":"),
    )
    (args.root / "replay.json").write_text(data)
    render(args.root)


def render(root):
    template = Path(__file__).with_suffix(".html").read_text()
    (root / "replay.html").write_text(
        template.replace(
            "__DATA__", (root / "replay.json").read_text().replace("<", r"\u003c")
        )
    )


if __name__ == "__main__":
    main()
