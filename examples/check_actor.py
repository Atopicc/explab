"""Check the standalone Framework actor arrays against a trusted SB3 checkpoint."""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO

from algorithms.graph import numpy_actor

from .learning import MaskedPolicy, Task


def verify(folder):
    model = PPO.load(folder / "model.zip", device="cpu")
    schema = json.loads((folder / "schema.json").read_text())
    masked = isinstance(model.policy, MaskedPolicy)
    if (
        schema["schema"] != (2 if masked else 1)
        or schema["actions"] != 19
        or schema["shape"] != [18, 8]
    ):
        raise ValueError("invalid actor schema")
    infer = numpy_actor(dict(np.load(folder / "actor.npz")))
    task = Task(macro=schema.get("macro", 1))
    samples = []
    for seed in (2, 3, 4, 5):
        x, _ = task.reset(seed=seed)
        for i in range(32):
            samples.append(x)
            x, _, done, limit, _ = task.step((i * 7 + seed) % 19)
            if done or limit:
                x, _ = task.reset()
    samples.extend([np.zeros((18, 8), "f"), np.ones((18, 8), "f")])
    x = np.array(samples)
    with torch.no_grad():
        ref = model.policy.get_distribution(
            torch.from_numpy(x)
        ).distribution.probs.numpy()
    raw = np.stack([infer(row) for row in samples])
    if masked:
        raw[:, :18][x[:, :, 7] == 0] = -1e8
    prob = np.exp(raw - raw.max(1, keepdims=True))
    prob /= prob.sum(1, keepdims=True)
    np.testing.assert_allclose(prob, ref, rtol=1e-4, atol=1e-4)
    np.testing.assert_array_equal(
        prob.argmax(1), model.predict(x, deterministic=True)[0]
    )
    return {
        "inputs": len(samples),
        "schema": schema["schema"],
        "max_probability_error": float(np.max(abs(prob - ref))),
        "decisions_matched": True,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("models", type=Path, nargs="+")
    args = p.parse_args()
    torch.set_num_threads(1)
    print(json.dumps({str(f): verify(f) for f in args.models}, indent=2))
