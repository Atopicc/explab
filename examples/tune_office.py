"""Run paired ROS 2 profile trials with a fixed horizon and retain failed runs."""

import argparse
import csv
import os
import subprocess
import sys
from pathlib import Path

from .mission_report import measure
from .native_sitl import NAMES
from .office import Office


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--agents", nargs="+", choices=NAMES, default=NAMES)
    parser.add_argument(
        "--profiles",
        nargs="+",
        type=Path,
        default=[Path("config/baseline.json"), Path("config/office.json")],
    )
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--steps", type=int, default=600)
    args = parser.parse_args()
    if min(args.repeat, args.steps) < 1 or len(set(args.agents)) != len(args.agents):
        parser.error("Expected positive limits and unique agents")
    args.out.mkdir(parents=True)
    profiles = []
    for i, source in enumerate(args.profiles):
        copy = args.out / f"{i}-{source.name}"
        copy.write_bytes(source.read_bytes())
        profiles.append(copy)
    world = Office()
    failed = False
    with (args.out / "trials.csv").open("x", newline="") as stream:
        table = csv.writer(stream)
        table.writerow(
            [
                "agent",
                "profile",
                "repeat",
                "stop",
                "seconds",
                "coverage_pct",
                "path_m",
                "time_to_95_s",
            ]
        )
        for trial in range(args.repeat):
            for agent in args.agents:
                for profile in profiles[:: (-1 if trial % 2 else 1)]:
                    folder = args.out / profile.stem / str(trial) / agent
                    folder.parent.mkdir(parents=True, exist_ok=True)
                    with folder.with_suffix(".log").open("x") as log:
                        result = subprocess.run(
                            [
                                sys.executable,
                                "-m",
                                "examples.native_sitl",
                                agent,
                                folder,
                                "--mission",
                                "--steps",
                                str(args.steps),
                            ],
                            env={
                                **os.environ,
                                "EXPLAB_PROFILE": str(profile.resolve()),
                                "EXPLAB_ROS": "2",
                                "EXPLAB_GUI": "",
                            },
                            check=False,
                            stdout=log,
                            stderr=subprocess.STDOUT,
                        )
                    row = [agent, profile.name, trial]
                    if result.returncode:
                        row += ["failed", "", "", "", ""]
                        failed = True
                    else:
                        metrics, *_ = measure(folder, world)
                        row += [
                            metrics[k]
                            for k in (
                                "stop",
                                "seconds",
                                "coverage_pct",
                                "path_m",
                                "time_to_95_s",
                            )
                        ]
                    table.writerow(row)
                    stream.flush()
                    print(row, flush=True)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
