"""Run the authors' ARiADNE policy and map simulator in a dedicated process."""

import argparse
import csv
import hashlib
import json
import os
import random
import sys
import time
from pathlib import Path

import numpy as np
import torch


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--map", type=int, default=1)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--steps", type=int, default=128)
    a = parser.parse_args()
    root = Path(".deps/research").resolve()
    source = root / "ariadne-local"
    checkpoint = root / "ARiADNE-ROS-Planner/src/scripts/model/checkpoint.pth"
    digest = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
    if digest != "faf89aa18de06f1d6fc8541463516bc1517c0b3544a61bf0a711f300b937bcc0":
        raise ValueError("unexpected checkpoint")
    out = a.out.resolve()
    if a.steps < 1 or not (source / f"maps/{a.map}.png").is_file():
        parser.error("select a positive step count and available map number")
    out.mkdir(parents=True)
    os.chdir(source)
    sys.path.insert(0, str(source))
    from agent import Agent
    from env import Env
    from model import PolicyNet
    from parameter import EMBEDDING_DIM, NODE_INPUT_DIM

    random.seed(a.seed)
    torch.set_num_threads(1)
    torch.manual_seed(a.seed)
    np.random.seed(a.seed)
    model = PolicyNet(NODE_INPUT_DIM, EMBEDDING_DIM)
    model.load_state_dict(
        torch.load(checkpoint, map_location="cpu", weights_only=True)["policy_model"],
        strict=True,
    )
    model.eval()
    env = Env(os.listdir("maps").index(f"{a.map}.png"))
    robot = Agent(model)
    env.evaluate_exploration_rate()
    initial = float(env.explored_rate)
    robot.update_planning_state(env.belief_info, env.robot_location)
    with (out / "steps.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["step", "x", "y", "distance_m", "free_fraction", "decision_ms"]
        )
        writer.writerow([0, 0, 0, 0, initial, 0])
        for i in range(1, a.steps + 1):
            start = time.perf_counter()
            pos, _ = robot.select_next_waypoint(robot.get_observation())
            dt = (time.perf_counter() - start) * 1000
            if not np.isfinite(pos).all() or np.array_equal(pos, env.robot_location):
                raise ValueError("invalid waypoint")
            env.step(pos)
            robot.update_planning_state(env.belief_info, env.robot_location)
            writer.writerow([i, *pos, env.travel_dist, env.explored_rate, dt])
            done = bool(robot.utility.sum() == 0)
            if done:
                break
    report = {
        "agent": "ARiADNE",
        "map": a.map,
        "seed": a.seed,
        "steps": i,
        "initial": initial,
        "free_fraction": float(env.explored_rate),
        "distance_m": float(env.travel_dist),
        "utility_exhausted": done,
        "checkpoint_sha256": digest,
    }
    (out / "summary.json").write_text(json.dumps(report, indent=2))
    print(report)


if __name__ == "__main__":
    main()
