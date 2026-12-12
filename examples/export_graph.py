import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO

from algorithms.graph import trace


def export(run, root):
    if json.loads((run / "schema.json").read_text())["schema"] != 1:
        raise ValueError("Runtime export requires unmasked schema 1")
    policy = PPO.load(run / "model.zip", device="cpu").policy

    def infer(x):
        with torch.no_grad():
            h = policy.extract_features(torch.from_numpy(x[None]))
            return policy.action_net(policy.mlp_extractor.forward_actor(h))[0].numpy()

    (root / "model").mkdir()
    shutil.copy(run / "actor.npz", root / "model")
    data = dict(np.load(root / "golden/input.npz"))
    data["valid"][0] = True
    data["ranges"][0] = 3
    data["hit"][0] = False
    np.savez(root / "golden/input.npz", **data)
    outputs = trace(data, infer)
    counts = outputs[:, :144].reshape(-1, 18, 8)[:, :, 7].sum(1)
    assert counts.min() == 0 and counts.max() == 18
    (root / "golden/expected.json").write_text(json.dumps(outputs.tolist()))
    schema = json.loads((run / "schema.json").read_text())
    schema.update(
        inputs="153 ENU unit rays, ranges in metres, float32",
        output="ENU m/s, yaw rad/s",
        reset="clear history before flagged input",
        atol=1e-4,
        rtol=1e-4,
        tie="first argmax",
    )
    (root / "params.json").write_text(json.dumps(schema, indent=2))
    readme = root / "README.md"
    readme.write_text(readme.read_text().replace("run_cloud", "run_graph"))
    path = root / "manifest.json"
    m = json.loads(path.read_text())
    m.update(
        algorithm="graph",
        model_format="NumPy FP32",
        sha256={
            str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in root.rglob("*")
            if f.is_file() and f != path
        },
    )
    path.write_text(json.dumps(m, indent=2))


if __name__ == "__main__":
    export(Path(sys.argv[1]), Path(sys.argv[2]))
