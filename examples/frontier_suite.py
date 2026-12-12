"""Controlled comparisons under the standard CPU benchmark contract."""

import argparse
from pathlib import Path

from algorithms.next_view import NextView
from algorithms.voxel_frontier import Frontier, NearestFrontier, UtilityFrontier

from .frontier_metrics import summarize
from .report import episode, save_csv

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--world", default="two_rooms")
    parser.add_argument("--steps", type=int, default=300)
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    a = parser.parse_args()
    a.out.mkdir(parents=True)
    rows = []
    for cls in [NearestFrontier, UtilityFrontier, Frontier, NextView]:
        for seed in a.seeds:
            rows.append(
                episode(
                    cls(),
                    cls.__name__,
                    a.world,
                    seed,
                    a.steps,
                    a.out / f"{cls.__name__}{seed}",
                )
            )
    save_csv(a.out / "episodes.csv", rows)
    summarize(a.out)
