"""Summarize fixed-budget runs without silently dropping unreached thresholds."""

import argparse
import csv
from pathlib import Path

import numpy as np

from .report import save_csv


def measure(rows):
    times = np.array([float(r["sim_s"]) for r in rows])
    fractions = np.array([float(r["reachable_free_coverage"]) for r in rows])
    dist = np.array([float(r["distance"]) for r in rows])
    if (
        len(rows) < 2
        or not np.isfinite([times, fractions, dist]).all()
        or np.any(np.diff(times) <= 0)
        or np.any(np.diff(fractions) < -1e-8)
        or np.any((fractions < 0) | (fractions > 1))
        or np.any(np.diff(dist) < 0)
    ):
        raise ValueError("invalid cumulative coverage trace")
    result = {
        "observed_s": times[-1] - times[0],
        "mean_observed_fraction": np.sum(
            (fractions[1:] + fractions[:-1]) * np.diff(times) * 0.5
        )
        / (times[-1] - times[0]),
    }
    for threshold in (80, 90, 95):
        hits = np.flatnonzero(fractions >= threshold / 100)
        result[f"time_{threshold}_s"] = times[hits[0]] - times[0] if hits.size else None
        result[f"distance_{threshold}_m"] = dist[hits[0]] if hits.size else None
    return result


def summarize(folder):
    with (folder / "episodes.csv").open() as f:
        episodes = list(csv.DictReader(f))
    results = []
    for record in episodes:
        name = record["agent"]
        if name not in ("NearestFrontier", "UtilityFrontier", "Frontier", "NextView"):
            raise ValueError("unexpected agent")
        with (folder / f"{name}{int(record['seed'])}" / "steps.csv").open() as f:
            measures = measure(list(csv.DictReader(f)))
        results.append(
            {
                k: record[k]
                for k in (
                    "agent",
                    "seed",
                    "world",
                    "collision",
                    "reason",
                    "reachable_free_coverage",
                    "distance",
                )
            }
            | measures
        )
    save_csv(folder / "thresholds.csv", results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    summarize(parser.parse_args().folder)
