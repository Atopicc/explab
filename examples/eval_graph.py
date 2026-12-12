import argparse
import json
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO

from algorithms.graph import GraphExplorer

from .report import episode, save_csv


class Controller:
    def __init__(self, mode, model, seed, macro=1):
        self.macro = macro
        self.decisions = 0
        self.graph = GraphExplorer()
        self.mode = mode
        self.model = model
        self.rng = np.random.default_rng(seed)
        self.invalid = 0

    def __call__(self, obs):
        x = self.graph.encode(obs)
        if (len(self.graph.history) - 1) % self.macro:
            return self.last
        self.decisions += 1
        if self.mode == "random":
            i = int(self.rng.integers(19))
        elif self.mode == "greedy":
            i = x[:, 3].argmax() if x[:, 7].any() else 18
        else:
            i = int(self.model.predict(x, deterministic=True)[0])
        self.invalid += int(i != 18 and not self.graph.valid[i])
        self.last = self.graph.decode(i)
        return self.last


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--checkpoint", type=Path, required=True)
    p.add_argument("--seeds", nargs="+", type=int, default=[100, 101, 102])
    p.add_argument("--world", default="two_rooms")
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    schema = json.loads(a.checkpoint.with_name("schema.json").read_text())
    if (
        schema["schema"] != (2 if schema.get("masked") else 1)
        or schema["shape"] != [18, 8]
        or schema["actions"] != 19
        or max(a.seeds) >= 1000
    ):
        raise ValueError("schema or holdout")
    torch.set_num_threads(1)
    model = PPO.load(a.checkpoint, device="cpu")
    if (
        schema.get("masked") != (model.policy.__class__.__name__ == "MaskedPolicy")
        and "masked" in schema
    ):
        raise ValueError("mask schema does not match checkpoint")
    a.out.mkdir(parents=True)
    (a.out / "evaluation.json").write_text(
        json.dumps(
            {
                "checkpoint": str(a.checkpoint),
                "seeds": a.seeds,
                "training": schema,
                "world": a.world,
            },
            indent=2,
        )
    )
    rows = []
    for mode in ("policy", "greedy", "random"):
        for seed in a.seeds:
            actor = Controller(mode, model, seed, schema.get("macro", 1))
            row = episode(actor, mode, a.world, seed, 300, a.out / f"{mode}{seed}")
            row["invalid_rate"] = actor.invalid / actor.decisions
            rows.append(row)
    save_csv(a.out / "episodes.csv", rows)


if __name__ == "__main__":
    main()
