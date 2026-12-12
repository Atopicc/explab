import argparse
import csv
import json
from pathlib import Path

from explab_framework.recording import read_tracks

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("bag", type=Path)
    p.add_argument("--topic", required=True)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    rows, info = read_tracks(a.bag, a.topic)
    a.out.mkdir(parents=True)
    with (a.out / "trajectory.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(["stamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw"])
        w.writerows(rows)
    (a.out / "summary.json").write_text(json.dumps(info, indent=2))
    print(info)
