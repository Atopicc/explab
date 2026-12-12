"""Connect a private Noetic research planner to the existing PX4 Gazebo runner."""

import argparse
import gzip
import json
import select
import subprocess
from collections import deque
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from explab import VelocityCommand
from explab_framework.metrics import traverse
from explab_framework.sitl import limit, observe

from .office import OFFSET, START, Office, export
from .report import save_csv

NAMES = ["TARE", "FUEL", "FAEP", "FALCON", "EPIC"]


def follow(target, p, yaw, tare):
    if target is None:
        return np.zeros(4)
    diff = np.asarray(target[:3]) + OFFSET - p
    if tare:
        diff[2] = 1.5 - p[2]
    heading = np.arctan2(diff[1], diff[0]) if tare else target[3]
    err = heading - yaw
    return limit(
        VelocityCommand(diff * 1.7, 2 * np.arctan2(np.sin(err), np.cos(err))),
        p,
        Office.size,
    )


class DepthBrake:
    """Limit approach speeds along the normals to recent observed surfaces."""

    def __init__(self):
        self.history = deque(maxlen=30)

    def apply(self, obs, act):
        self.history.append(obs.scan.points())
        pts = np.concatenate(self.history)
        delta = pts - obs.state.pose.position_m
        distance = np.linalg.norm(delta, axis=1)
        ids = np.flatnonzero((distance < 1.1) & (distance > 0.01))
        v = act[:3].copy()
        for j in ids[np.argsort(distance[ids])]:
            normal = delta[j] / distance[j]
            bound = max(0.0, distance[j] - 0.62)
            v -= max(0.0, v @ normal - bound) * normal
        return np.r_[
            v * min(1.0, 0.35 / max(np.linalg.norm(v), 1e-9)),
            np.clip(act[3], -1.2, 1.2),
        ]


def run(name, out, steps):
    out = out.resolve()
    out.mkdir(parents=True)
    w = Office()
    if np.any(
        ((w.mesh[:, 0] <= START + 0.5) & (w.mesh[:, 1] >= START - 0.5)).all(axis=1)
    ):
        raise ValueError("launch cube intersects geometry")
    export(w, out)
    (out / "manifest.json").write_text(
        json.dumps(
            {
                "agent": name,
                "depth_brake": name == "FUEL",
                "world": w.name,
                "steps": steps,
                "size": w.size.tolist(),
                "start": START.tolist(),
                "offset": OFFSET.tolist(),
                "boxes": w.mesh.tolist(),
            }
        )
    )
    brake = DepthBrake()
    rows = []
    seen = set()
    with ExitStack() as stack:

        def start(args, log):
            child = stack.enter_context(
                subprocess.Popen(
                    args,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=stack.enter_context((out / log).open("x")),
                    text=True,
                )
            )
            stack.callback(child.stdin.close)
            return child

        worker = start(["scripts/native_planner.sh", name, str(out)], "worker.log")
        if (
            not select.select([worker.stdout], [], [], 45)[0]
            or worker.stdout.readline().strip() != "ready"
        ):
            raise RuntimeError("planner startup failed")
        driver = start(
            [
                "scripts/sitl_loop.sh",
                str(out / "sim"),
                str(out / "room.sdf"),
                str(steps),
                name,
            ],
            "driver.log",
        )
        record = stack.enter_context(
            gzip.open(out / "sensors.jsonl.gz", "wt", compresslevel=1)
        )
        prev = START
        distance = 0.0
        moving = 0
        initial = None
        try:
            for i in range(steps + 1):
                line = driver.stdout.readline()
                if not line:
                    raise RuntimeError("SITL stopped")
                packet = json.loads(line)
                obs = observe(packet[:7])
                p = obs.state.pose.position_m
                if w.blocked(prev, p):
                    raise RuntimeError(f"clearance violation at {p}")
                if i:
                    distance += np.linalg.norm(p - prev)
                else:
                    initial = p.copy()
                prev = p
                s = obs.scan
                v = s.valid
                seen.update(traverse(s.origins[v], s.directions[v], s.ranges_m[v]))
                worker.stdin.write(json.dumps(packet[:5] + packet[7:]) + "\n")
                worker.stdin.flush()
                if not select.select([worker.stdout], [], [], 1)[0]:
                    raise TimeoutError("ROS worker")
                target = json.loads(worker.stdout.readline())
                x, y, z, r = packet[3]
                yaw = np.arctan2(2 * (r * z + x * y), 1 - 2 * (y * y + z * z))
                act = (
                    follow(target, p, yaw, name == "TARE") if i < steps else np.zeros(4)
                )
                if name == "FUEL":
                    act = brake.apply(obs, act)
                print(
                    json.dumps(act.tolist(), allow_nan=False),
                    file=driver.stdin,
                    flush=True,
                )
                record.write(line)
                moving += int(np.linalg.norm(act[:2]) > 0.1)
                rows.append(
                    {
                        "tick": i,
                        "stamp_ns": packet[0],
                        "x": p[0],
                        "y": p[1],
                        "z": p[2],
                        "yaw": yaw,
                        "distance": distance,
                        "seen": len(seen),
                        "target": json.dumps(target),
                        "vx": act[0],
                        "vy": act[1],
                        "vz": act[2],
                        "rate": act[3],
                    }
                )
        finally:
            if rows:
                save_csv(out / "trajectory.csv", rows)
        worker.stdin.close()
        if driver.wait() or worker.wait():
            raise RuntimeError("child process failed")
    if "process has died" in (out / "launch.log").read_text(errors="replace"):
        raise RuntimeError("ROS node died")
    reach = max(
        np.linalg.norm([r["x"] - initial[0], r["y"] - initial[1]]) for r in rows
    )
    result = {
        "agent": name,
        "steps": steps,
        "seconds": (rows[-1]["stamp_ns"] - rows[0]["stamp_ns"]) / 1e9,
        "horizontal_commands": moving,
        "path_m": distance,
        "max_xy_m": reach,
        "observed_voxels": len(seen),
        "initial_voxels": rows[0]["seen"],
    }
    print(result, flush=True)
    if moving < 5 or reach < 0.4 or len(seen) <= rows[0]["seen"]:
        raise RuntimeError("insufficient exploration")
    (out / "summary.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("name", choices=NAMES)
    parser.add_argument("out", type=Path)
    parser.add_argument("--steps", type=int, default=70)
    a = parser.parse_args()
    run(a.name, a.out, a.steps)
