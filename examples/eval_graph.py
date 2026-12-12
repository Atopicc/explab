import argparse
import json
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO

from algorithms.graph import GraphExplorer

from .report import episode, save_csv


class Controller:
    def __init__(self, mode, model, seed):
        self.graph = GraphExplorer()
        self.mode = mode
        self.model = model
        self.rng = np.random.default_rng(seed)
        self.invalid = 0

    def __call__(self, obs):
        x = self.graph.encode(obs)
        if self.mode == "random":
            i = int(self.rng.integers(19))
        elif self.mode == "greedy":
            i = x[:, 3].argmax() if x[:, 7].any() else 18
        else:
            i = int(self.model.predict(x, deterministic=True)[0])
        self.invalid += int(i != 18 and not self.graph.valid[i])
        return self.graph.decode(i)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--checkpoint", type=Path, required=True)
    p.add_argument("--seeds", nargs="+", type=int, default=[100, 101, 102])
    p.add_argument("--world", default="two_rooms")
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    schema = json.loads(a.checkpoint.with_name("schema.json").read_text())
    if (
        schema["schema"] != 1
        or schema["shape"] != [18, 8]
        or schema["actions"] != 19
        or max(a.seeds) >= 1000
    ):
        raise ValueError("schema or holdout")
    torch.set_num_threads(1)
    model = PPO.load(a.checkpoint, device="cpu")
    a.out.mkdir(parents=True)
    rows = []
    for mode in ("policy", "greedy", "random"):
        for seed in a.seeds:
            actor = Controller(mode, model, seed)
            row = episode(actor, mode, a.world, seed, 300, a.out / f"{mode}{seed}")
            row["invalid_rate"] = actor.invalid / row["tick"]
            rows.append(row)
    save_csv(a.out / "episodes.csv", rows)


if __name__ == "__main__":
    main()
