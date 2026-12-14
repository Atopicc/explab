"""Closed-loop EXPLAB controllers on a disposable local PX4 + Gazebo instance."""

import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from explab_framework.metrics import Evaluator
from explab_framework.sim import Sim
from explab_framework.sitl import launch_clearance, limit, observe

from algorithms.cloud_greedy import Cloud
from algorithms.next_view import NextView
from algorithms.voxel_frontier import Frontier, NearestFrontier, UtilityFrontier

from .native_sitl import NAMES
from .report import save_csv
from .sitl_scene import build, export

AGENTS = {
    c.__name__: c for c in (Cloud, Frontier, NearestFrontier, UtilityFrontier, NextView)
}


def controller(name, checkpoint, seed, out=None):
    if name == "GraphSAC":
        from .sitl_ariadne import Ariadne

        return Ariadne(seed, checkpoint, out)
    if name == "ARiADNE":
        from .sitl_ariadne import Ariadne

        return Ariadne(seed)
    if name in AGENTS:
        return launch_clearance(AGENTS[name]())
    from .eval_graph import PPO, Controller, torch

    torch.set_num_threads(1)
    if name == "GraphGreedy":
        return Controller("greedy", None, seed)
    schema = json.loads(checkpoint.with_name("schema.json").read_text())
    if schema["shape"] != [18, 8] or schema["actions"] != 19:
        raise ValueError("checkpoint schema")
    return Controller(
        "policy", PPO.load(checkpoint, device="cpu"), seed, schema.get("macro", 1)
    )


def run(a):
    office = a.world == "office"
    if office:
        from .office import START, Office
        from .office import export as export_office
        from .office_mission import Coverage

        w = Office()
        evaluator = Coverage()
    else:
        w = build(a.world, a.seed)
        evaluator = Evaluator(Sim(w))
    out = a.out.resolve()
    out.mkdir(parents=True)
    agent = controller(a.agent, a.checkpoint, a.seed, out)
    if office:
        agent.set_office_origin(START[:2])
        export_office(w, out)
        (out / "cutaway").mkdir()
        export_office(w, out / "cutaway", walls_only=True)
    else:
        export(w, out / "room.sdf")
    (out / "manifest.json").write_text(
        json.dumps(
            {
                **vars(a),
                **getattr(agent, "provenance", {}),
                "backend": "PX4 SITL gz_x500_depth",
                "pose": "Gazebo model ground truth",
                "velocity": "PX4 odometry",
                "size": w.size.tolist(),
                "boxes": w.mesh.tolist(),
            },
            default=str,
            indent=2,
        )
    )
    rows = []
    frames = []
    distance = 0
    prev = None
    start = 0
    with (
        (out / "driver.log").open("x") as log,
        subprocess.Popen(
            [
                "scripts/sitl_loop.sh",
                str(out / "sim"),
                str(out / "room.sdf"),
                str(a.steps),
                *(["ARiADNE"] if office else []),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=log,
            text=True,
        ) as child,
    ):
        try:
            for i in range(a.steps + 1):
                line = child.stdout.readline()
                if not line:
                    raise RuntimeError(f"SITL stopped, see {out}/driver.log")
                packet = json.loads(line)
                obs = observe(packet[:7])
                s = obs.scan
                p = obs.state.pose.position_m
                if not i:
                    start = s.stamp_ns
                else:
                    distance += float(np.linalg.norm(p - prev))
                if w.blocked(prev if i else p, p):
                    raise RuntimeError(f"clearance violation at {p}")
                prev = p
                coverage = (
                    evaluator.update(packet) / evaluator.total
                    if office
                    else evaluator.update(s)
                )
                action = np.zeros(4)
                if i < a.steps:
                    cmd = agent(obs)
                    raw = np.r_[cmd.linear_enu_mps, cmd.yaw_rate_radps]
                    action = limit(cmd, p, w.size)
                    frames.append(
                        (
                            p,
                            obs.state.pose.quat_xyzw,
                            obs.state.linear,
                            s.origins,
                            s.directions,
                            s.ranges_m,
                            s.hit,
                            s.valid,
                            s.stamp_ns,
                            raw,
                        )
                    )
                print(
                    json.dumps(action.tolist(), allow_nan=False),
                    file=child.stdin,
                    flush=True,
                )
                if office and i % 25 == 0:
                    print(
                        f"tick={i} position={p.round(2)} distance={distance:.2f} coverage={coverage:.4f} decisions={agent.decisions}",
                        flush=True,
                    )
                rows.append(
                    {
                        "tick": i,
                        "seconds": (s.stamp_ns - start) / 1e9,
                        "x": p[0],
                        "y": p[1],
                        "z": p[2],
                        "distance": distance,
                        "coverage": coverage,
                        "skew_ms": abs(packet[0] - packet[1]) / 1e6,
                        "vx": action[0],
                        "vy": action[1],
                        "vz": action[2],
                        "yaw_rate": action[3],
                    }
                )
        finally:
            child.stdin.close()
            if rows:
                save_csv(out / "trajectory.csv", rows)
            if frames:
                np.savez_compressed(
                    out / "observations.npz",
                    **dict(
                        zip(
                            [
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
                            ],
                            zip(*frames),
                        )
                    ),
                )
        if child.wait() != 0:
            raise RuntimeError("driver failed")
    result = {
        **getattr(agent, "provenance", {}),
        "decisions": getattr(agent, "decisions", a.steps),
        "agent": a.agent,
        "world": a.world,
        "steps": a.steps,
        "seconds": rows[-1]["seconds"],
        "distance": distance,
        "coverage": coverage,
        "initial": rows[0]["coverage"],
        "max_skew_ms": max(r["skew_ms"] for r in rows),
    }
    print(result)
    (out / "summary.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--agent",
        choices=[*NAMES, *AGENTS, "ARiADNE", "GraphSAC", "GraphGreedy", "GraphPPO"],
        default="Cloud",
    )
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument(
        "--world",
        choices=["office", "cafe", "library", "depot", "two_rooms", "empty", "shelves"],
        default="two_rooms",
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--steps", type=int, default=60)
    parser.add_argument("--out", type=Path, required=True)
    a = parser.parse_args()
    if a.agent == "GraphSAC" and a.checkpoint is None:
        parser.error("GraphSAC requires an ariadne or large --checkpoint")
    if a.agent == "GraphPPO" and a.checkpoint is None:
        a.checkpoint = Path("runs/framework/masked-cpu/model.zip")
    if a.steps < 1:
        parser.error("positive steps required")
    if a.agent in NAMES:
        if a.world != "office":
            parser.error("select --world office for the native ROS planners")
        from .native_sitl import run as native_run

        native_run(a.agent, a.out, a.steps)
    elif a.world == "office" and a.agent not in ("ARiADNE", "GraphSAC"):
        parser.error(
            "office requires a native ROS planner or single-robot graph policy"
        )
    else:
        run(a)
