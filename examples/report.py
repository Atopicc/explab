import argparse
import csv
import json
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


def episode(agent, name, world, seed, steps, out):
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
    clock = time.perf_counter
    start = clock()
    prev = 0
    action = 0
    while True:
        a = clock()
        obs = s.observe()
        b = clock()
        f = e.update(obs.scan)
        c = clock()
        reason = "collision" if s.collision else "timeout" if s.tick >= steps else ""
        if not reason:
            cmd = agent(obs)
        d = clock()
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
    result = dict(
        agent=name,
        world=world,
        seed=seed,
        initial=rows[0]["reachable_free_coverage"],
        **rows[-1],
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
