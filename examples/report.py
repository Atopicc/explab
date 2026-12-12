import argparse
import csv
import json
import platform
import subprocess
import time
from pathlib import Path

import numpy as np
from explab_framework.metrics import Evaluator
from explab_framework.sim import Sim, World


def save_csv(path, rows):
    with path.open("w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def episode(agent, name, world, seed, steps, out, sensor=None):
    if steps < 1:
        raise ValueError("positive steps required")
    out = Path(out)
    out.mkdir(parents=True)
    w = World(world, seed)
    s = Sim(w)
    e = Evaluator(s)

    def git(*args):
        return subprocess.run(
            ["git", *args], text=True, capture_output=True, check=False
        ).stdout.strip()

    import importlib.metadata as md

    manifest = {
        "agent": name,
        "backend": "numpy"
        if sensor is None
        else "Gazebo rendered depth with kinematic pose",
        "version": md.version("explab-framework"),
        "split": "holdout" if hasattr(agent, "model") else "benchmark",
        "position_source": "simulated perfect pose",
        "privileged_actor_inputs": False,
        "evaluation_truth": True,
        "target_voxels": len(e.target),
        "metric": "reachable_free_coverage",
        "hardware": {
            "architecture": platform.machine(),
            "os": platform.platform(),
            "cpu": next(
                (
                    x.split(":", 1)[1].strip()
                    for x in Path("/proc/cpuinfo").read_text().splitlines()
                    if x.startswith("model name")
                ),
                "unknown",
            ),
        },
        "sensor": {
            "mode": "pinhole",
            "u": [-1.3, 1.3],
            "v": [-0.9, 0.9],
            "noise": 0,
            "dropout": 0,
            "frame": "enu",
        },
        "motion": "bounded translational acceleration and yaw",
        "macro_ticks": getattr(agent, "macro", 1),
        "energy_j": None,
        "energy_note": "no power model",
        "world": world,
        "seed": seed,
        "steps": steps,
        "boxes": w.mesh.tolist(),
        "git": git("rev-parse", "HEAD"),
        "dirty": bool(git("status", "--porcelain")),
        "packages": {x.name: x.version for x in md.distributions()},
        "dt": 0.2,
        "radius": 0.25,
        "speed": 1,
        "acceleration": 2,
        "camera": [17, 9, 3],
        "voxel": 0.25,
        "start": s.p.tolist(),
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2))
    rows, positions = [], []
    frames = {
        k: []
        for k in (
            "position",
            "quat",
            "velocity",
            "origins",
            "directions",
            "ranges",
            "hit",
            "valid",
            "stamps",
            "actions",
        )
    }
    clock = time.perf_counter
    start = clock()
    prev = 0
    action = 0
    while True:
        a = clock()
        obs = s.observe() if sensor is None else sensor(s)
        b = clock()
        f = e.update(obs.scan)
        c = clock()
        reason = "collision" if s.collision else "timeout" if s.tick >= steps else ""
        if not reason:
            cmd = agent(obs)
        d = clock()
        if not reason:
            scan = obs.scan
            for k, value in zip(
                frames,
                [
                    s.p.copy(),
                    obs.state.pose.quat_xyzw,
                    s.v.copy(),
                    scan.origins,
                    scan.directions,
                    scan.ranges_m,
                    scan.hit,
                    scan.valid,
                    scan.stamp_ns,
                    np.r_[cmd.linear_enu_mps, cmd.yaw_rate_radps],
                ],
            ):
                frames[k].append(value)
        positions.append(s.p.copy())
        rows.append(
            {
                "tick": s.tick,
                "reachable_free_coverage": f,
                "gain": f - prev,
                "distance": s.distance,
                "sim_s": s.tick * 0.2,
                "wall_s": d - start,
                "collision": s.collision,
                "reason": reason,
                "sensing": b - a,
                "evaluator": c - b,
                "agent_s": d - c,
                "previous_action": action,
            }
        )
        if reason:
            break
        prev = f
        s.step(cmd.linear_enu_mps, cmd.yaw_rate_radps)
        action = clock() - d
    save_csv(out / "steps.csv", rows)
    np.savez(out / "trajectory.npz", position_m=positions)
    np.savez_compressed(out / "observations.npz", **frames)
    result = dict(
        collisions=int(s.collision),
        target_voxels=len(e.target),
        agent=name,
        world=world,
        seed=seed,
        initial=rows[0]["reachable_free_coverage"],
        **rows[-1],
    )
    for key in ("sensing", "evaluator", "agent_s", "previous_action"):
        selection = (
            rows[:-1]
            if key == "agent_s"
            else rows[1:]
            if key == "previous_action"
            else rows
        )
        for q in (50, 95):
            result[f"{key.removesuffix('_s')}_p{q}_ms"] = float(
                np.percentile([r[key] for r in selection], q) * 1000
            )
    (out / "summary.json").write_text(json.dumps(result, indent=2))
    import matplotlib.pyplot as plt

    plt.plot([x["sim_s"] for x in rows], [x["reachable_free_coverage"] for x in rows])
    plt.xlabel("Simulation time (s)")
    plt.ylabel("Reachable free coverage")
    plt.ylim(0, 1)
    plt.savefig(out / "coverage.png")
    plt.close()
    print(
        name,
        seed,
        s.tick,
        reason,
        round(s.distance, 3),
        round(result["initial"], 3),
        round(f, 3),
        flush=True,
    )
    return result


def main(cls):
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", default="two_rooms")
    parser.add_argument("--steps", type=int, default=300)
    parser.add_argument("--out", type=Path, required=True)
    if cls:
        parser.add_argument("--seed", type=int, default=42)
    else:
        parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    args = parser.parse_args()
    if cls:
        return episode(cls(), cls.__name__, args.world, args.seed, args.steps, args.out)
    import matplotlib.pyplot as plt

    from algorithms.cloud_greedy import Cloud
    from algorithms.voxel_frontier import Frontier

    args.out.mkdir(parents=True)
    rows = []
    for algo in (Cloud, Frontier):
        for seed in args.seeds:
            rows.append(
                episode(
                    algo(),
                    algo.__name__,
                    args.world,
                    seed,
                    args.steps,
                    args.out / f"{algo.__name__}{seed}",
                )
            )
    save_csv(args.out / "episodes.csv", rows)
    plt.bar(
        [r["agent"] + str(r["seed"]) for r in rows],
        [r["reachable_free_coverage"] for r in rows],
    )
    plt.ylabel("Final reachable free coverage")
    plt.savefig(args.out / "summary.png")
