"""Connect a native ROS research planner to the existing PX4 Gazebo runner."""

import argparse
import gzip
import json
import os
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
    if len(target) == 7:
        diff += np.asarray(target[4:]) / 1.7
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


class Rescan:
    """Briefly rotate a blocked depth camera to refresh the local map."""

    def __init__(self, retreat=False):
        self.retreat = retreat
        self.trace = deque(maxlen=300)
        self.back = None
        self.last_back = -100_000_000_000
        self.positions = deque(maxlen=55)
        self.until = 0

    def apply(self, packet, act):
        now = packet[0]
        xy = np.array(packet[2][:2])
        self.trace.append(xy)
        if now >= self.until:
            self.positions.append(packet[2][:2])
            if (
                len(self.positions) == 55
                and np.ptp(self.positions, axis=0).max() < 0.38
            ):
                self.until = now + 6_000_000_000
                self.back = None
                if self.retreat and now - self.last_back > 60_000_000_000:
                    # Back out toward a recent pose, subject to live lidar limits.
                    for point in reversed(self.trace):
                        if np.linalg.norm(point - xy) >= 1.2:
                            self.back = point
                            self.last_back = now
                            break
                self.positions.clear()
        if now < self.until:
            v = np.zeros(2)
            if self.back is not None:
                delta = self.back - xy
                v = delta * min(1.0, 0.28 / max(np.linalg.norm(delta), 1e-6))
            return np.array([*v, act[2], 1.1])
        return act


def wall_guard(packet, act, slide=False, margin=0.55):
    """Constrain closing velocity using body-height lidar, never the map."""
    from .office_mission import beams

    cloud = packet[:7] + packet[8] if len(packet) == 9 else packet
    origin, dirs, ranges = beams(cloud)
    p = np.asarray(packet[2][:2])
    delta = origin + dirs * ranges[:, None] - p
    d = np.linalg.norm(delta, axis=1)
    # Discard rotor returns. Keep closest surface per angular sector.
    near = np.flatnonzero((d > 0.38) & (d < 1.2))
    v = act.copy()
    sectors = set()
    normals = []
    for j in near[np.argsort(d[near])]:
        n = delta[j] / d[j]
        # Adjacent returns on a flat wall constrain the same normal.
        # Repeated radial projections would also cancel tangential motion.
        if slide:
            if any(n @ existing > 0.45 for existing in normals):
                continue
            normals.append(n)
        sector = int(np.floor(np.arctan2(n[1], n[0]) * 36 / np.pi))
        if sector in sectors:
            continue
        sectors.add(sector)
        bound = max(-0.16, 0.9 * (d[j] - margin))
        v[:2] -= max(0, v[:2] @ n - bound) * n
    v[:3] *= min(1.0, 0.4 / max(1e-9, np.linalg.norm(v[:3])))
    v[3] = np.clip(v[3], -1.2, 1.2)
    return v


def run(name, out, steps, mission=False):
    out = out.resolve()
    out.mkdir(parents=True)
    w = Office()
    if mission:
        from .office_mission import Mission
    guard = mission
    rescan = Rescan(retreat=True) if mission and name in ("FALCON", "FAEP") else None
    margin = 0.68 if name in ("FALCON", "EPIC") else 0.55
    reason = None
    if np.any(
        ((w.mesh[:, 0] <= START + 0.5) & (w.mesh[:, 1] >= START - 0.5)).all(axis=1)
    ):
        raise ValueError("launch cube intersects geometry")
    export(w, out)
    if os.getenv("EXPLAB_GUI"):
        (out / "cutaway").mkdir()
        export(w, out / "cutaway", walls_only=True)
    (out / "manifest.json").write_text(
        json.dumps(
            {
                "agent": name,
                "mission": mission,
                "gui": bool(os.getenv("EXPLAB_GUI")),
                "lidar_filter": "adjacent-azimuth-v1"
                if name in ("TARE", "EPIC")
                else None,
                "ros": os.getenv("EXPLAB_ROS", "2"),
                "instance": int(os.getenv("EXPLAB_INSTANCE", "7")),
                "planner_rmw": os.getenv("EXPLAB_PLANNER_RMW", "rmw_cyclonedds_cpp")
                if os.getenv("EXPLAB_ROS", "2") == "2"
                else None,
                "wall_guard": guard,
                "slide": False,
                "guard_margin": margin,
                "rescan": bool(rescan),
                "retreat": bool(rescan),
                "depth_brake": name in ("FUEL", "FAEP", "FALCON"),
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
                    env={**os.environ, "EXPLAB_FEEDFORWARD": "1" if mission else ""},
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
                *(["--guard"] if guard else []),
            ],
            "driver.log",
        )
        record = stack.enter_context(
            gzip.open(out / "sensors.jsonl.gz", "wt", compresslevel=1)
        )
        if mission:
            evaluation = Mission(out)
            stack.callback(evaluation.log.close)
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
                if i and np.linalg.norm(p - prev) > 0.8:
                    print("null", file=driver.stdin, flush=True)
                    raise RuntimeError(
                        f"pose discontinuity at sample {i}: {prev} to {p}"
                    )
                if w.blocked(prev, p):
                    print("null", file=driver.stdin, flush=True)
                    raise RuntimeError(f"clearance violation at {p}")
                if i:
                    distance += np.linalg.norm(p - prev)
                else:
                    initial = p.copy()
                prev = p
                s = obs.scan
                v = s.valid
                seen.update(traverse(s.origins[v], s.directions[v], s.ranges_m[v]))
                worker.stdin.write(
                    json.dumps(
                        packet[:5] + (packet[7:8] if len(packet) == 9 else packet[7:])
                    )
                    + "\n"
                )
                worker.stdin.flush()
                if not select.select([worker.stdout], [], [], 1)[0]:
                    raise TimeoutError("ROS worker")
                target = json.loads(worker.stdout.readline())
                x, y, z, r = packet[3]
                yaw = np.arctan2(2 * (r * z + x * y), 1 - 2 * (y * y + z * z))
                if mission:
                    covered, reason = evaluation.update(packet, distance)
                    if os.getenv("EXPLAB_GUI") and (out / "stop").exists():
                        reason = "user_stop"
                act = (
                    follow(target, p, yaw, name == "TARE")
                    if i < steps and not reason
                    else np.zeros(4)
                )
                if name in ("FUEL", "FAEP", "FALCON"):
                    act = brake.apply(obs, act)
                if guard and not reason and i < steps:
                    if rescan:
                        act = rescan.apply(packet, act)
                    act = wall_guard(packet, act, margin=margin)
                print(
                    json.dumps(None if reason else act.tolist(), allow_nan=False),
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
                if mission:
                    rows[-1]["covered_cells"] = covered
                    if reason:
                        break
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
        "steps": len(rows) - 1,
        "seconds": (rows[-1]["stamp_ns"] - rows[0]["stamp_ns"]) / 1e9,
        "horizontal_commands": moving,
        "path_m": distance,
        "max_xy_m": reach,
        "observed_voxels": len(seen),
        "initial_voxels": rows[0]["seen"],
    }
    if mission:
        result.update(
            stop=reason or "horizon",
            covered_cells=covered,
            total_cells=evaluation.coverage.total,
            coverage_pct=100 * covered / evaluation.coverage.total,
        )
        (out / "mission.json").write_text(json.dumps(result, indent=2))
    print(result, flush=True)
    if moving < 5 or reach < 0.4 or len(seen) <= rows[0]["seen"]:
        raise RuntimeError("insufficient exploration")
    (out / "summary.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("name", choices=NAMES)
    parser.add_argument("out", type=Path)
    parser.add_argument("--steps", type=int, default=70)
    parser.add_argument("--mission", action="store_true")
    a = parser.parse_args()
    run(a.name, a.out, a.steps, a.mission)
