"""Verify native ROS 2 dependencies, then feed a recorded SITL sensor stream."""

import argparse
import gzip
import json
import math
import os
import select
import subprocess
import time
from pathlib import Path


def check_libraries(name, libs):
    if "librclcpp.so" not in libs or any(
        k in libs
        for k in ("libroscpp", "librosconsole", "librostime", "/noetic/", "not found")
    ):
        raise RuntimeError(f"{name}: missing libraries or ROS 1 dependency")


def check_targets(name, targets):
    expected = 4 if name in ("EPIC", "TARE") else 7
    valid = [t for t in targets if t is not None]
    if len(valid) < 5 or any(
        not isinstance(t, list)
        or len(t) != expected
        or not all(type(x) in (float, int) and math.isfinite(x) for x in t)
        for t in valid
    ):
        raise RuntimeError(f"{name}: insufficient or invalid planner output")
    return len(valid)


def replay(source, out, frames):
    name = json.loads((source / "manifest.json").read_text())["agent"]
    if name not in ("TARE", "FAEP", "FUEL", "FALCON", "EPIC"):
        raise ValueError(name)
    out.mkdir(parents=True)
    with (out / "libraries.txt").open("x") as f:
        for kind in ["node"] if name == "TARE" else ["node", "traj"]:
            exe = f".deps/ros2install/lib/explab_planners/{name}_{kind}"
            libs = subprocess.check_output(
                ["scripts/ros2_env.sh", "ldd", exe], text=True
            )
            print(exe, libs, sep="\n", file=f)
            check_libraries(exe, libs)
    with (
        gzip.open(source / "sensors.jsonl.gz", "rt") as stream,
        (out / "worker.log").open("w") as log,
        subprocess.Popen(
            ["scripts/native_planner.sh", name, str(out.resolve())],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=log,
            text=True,
            env={**os.environ, "EXPLAB_ROS": "2", "EXPLAB_FEEDFORWARD": "1"},
        ) as p,
    ):
        targets = []
        try:
            if (
                not select.select([p.stdout], [], [], 40)[0]
                or p.stdout.readline().strip() != "ready"
            ):
                raise RuntimeError(f"{name} failed startup")
            for i in range(frames):
                packet = json.loads(next(stream))
                data = packet[:5] + (packet[7:8] if len(packet) == 9 else packet[7:])
                print(json.dumps(data), file=p.stdin, flush=True)
                if not select.select([p.stdout], [], [], 3)[0]:
                    raise TimeoutError(name)
                response = p.stdout.readline()
                if not response:
                    raise RuntimeError(f"{name} exited")
                targets.append(json.loads(response))
                time.sleep(0.2)
        finally:
            p.stdin.close()
            (out / "targets.json").write_text(json.dumps(targets))
        if p.wait(timeout=20):
            raise RuntimeError(f"{name}: worker failure, see {out}/worker.log")
    count = check_targets(name, targets)
    evidence = json.loads((out / "nodes.json").read_text())
    expected = [name + "_node"] + ([] if name in ("TARE", "FAEP") else [name + "_traj"])
    if (
        evidence["distro"] != "jazzy"
        or sorted(n["executable"] for n in evidence["nodes"]) != expected
    ):
        raise RuntimeError(f"{name}: unexpected ROS graph")
    summary = {"agent": name, "frames": frames, "valid_targets": count, **evidence}
    (out / "replay.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(name, count, "valid targets in", frames, "frames", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--frames", type=int, default=60)
    args = parser.parse_args()
    replay(args.source, args.out, args.frames)
