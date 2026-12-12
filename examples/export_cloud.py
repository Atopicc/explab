import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from explab.replay import replay
from explab_framework.sim import Sim, World

from algorithms.cloud_greedy import Cloud


def export(root):
    (root / "golden").mkdir(parents=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "pip",
            "wheel",
            "--no-deps",
            "--no-build-isolation",
            "-w",
            str(root / "packages"),
            "./shared",
            "./algorithms",
            "./runtime",
        ],
        check=True,
    )
    data = {
        k: []
        for k in ["position", "quat", "directions", "ranges", "hit", "valid", "reset"]
    }
    for seed in (42, 1):
        s = Sim(World("two_rooms", seed))
        controller = Cloud()
        for t in range(64):
            obs = s.observe(dropout=1 if t == 50 else 0)
            scan = obs.scan
            for key, value in zip(
                data,
                [
                    s.p,
                    obs.state.pose.quat_xyzw,
                    scan.directions,
                    scan.ranges_m,
                    scan.hit,
                    scan.valid,
                    t == 0,
                ],
            ):
                data[key].append(value)
            cmd = controller(obs)
            s.step(cmd.linear_enu_mps, cmd.yaw_rate_radps)
    np.savez(root / "golden/input.npz", **data)
    (root / "golden/expected.json").write_text(json.dumps(replay(data, Cloud)))
    (root / "params.json").write_text(
        json.dumps(
            {
                "frame": "enu",
                "shape": [153, 3],
                "dtype": "float32",
                "max_range_m": 3,
                "output": "ENU m/s, yaw rad/s, visit count",
                "reset": "before flagged input",
            }
        )
    )
    (root / "README.md").write_text(
        "Offline only. Install reviewed wheels with numpy. Run python -m explab_runtime.run_cloud PATH. Roll back by reinstalling a prior reviewed bundle in a fresh environment. Checksums do not authenticate publishers."
    )
    manifest = {
        "schema_version": 1,
        "algorithm": "cloud",
        "version": "0.1.0",
        "python": ">=3.10",
        "dependencies": ["numpy", "explab", "explab-cloud", "explab-runtime"],
        "git": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        "dirty": bool(subprocess.check_output(["git", "status", "--porcelain"])),
        "sha256": {
            str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in root.rglob("*")
            if f.is_file()
        },
    }
    (root / "manifest.json").write_text(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    export(Path(sys.argv[1]))
