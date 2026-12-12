"""Open-loop replay. No access to the world, evaluator or original controller."""

import argparse
from pathlib import Path

import numpy as np
from explab import Observation, Pose, RangeScan, RobotState


def verify(path, agent):
    with np.load(path / "observations.npz", allow_pickle=False) as data:
        arrays = {k: data[k] for k in data}
    n = len(arrays["actions"])
    if (
        not n
        or any(len(x) != n for x in arrays.values())
        or np.any(np.diff(arrays["stamps"]) <= 0)
    ):
        raise ValueError("misaligned recording")
    for i, t in enumerate(arrays["stamps"]):
        p = Pose(arrays["position"][i], arrays["quat"][i], int(t))
        scan = RangeScan(
            *(
                arrays[k][i]
                for k in ("origins", "directions", "ranges", "hit", "valid")
            ),
            int(t),
            3.0,
        )
        cmd = agent(Observation(RobotState(p, arrays["velocity"][i]), scan))
        np.testing.assert_allclose(
            np.r_[cmd.linear_enu_mps, cmd.yaw_rate_radps],
            arrays["actions"][i],
            rtol=0,
            atol=1e-6,
            err_msg=f"frame {i}",
        )
    return n


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("path", type=Path)
    parser.add_argument("--checkpoint", type=Path)
    args = parser.parse_args()
    import json

    manifest = json.loads((args.path / "manifest.json").read_text())
    name = manifest["agent"]
    if manifest.get("backend") == "PX4 SITL gz_x500_depth":
        from .run_sitl import controller

        if name == "GraphPPO" and not args.checkpoint:
            parser.error("use --checkpoint with a trusted model for PPO replay")
        agent = controller(name, args.checkpoint, manifest["seed"])
    elif name == "Cloud":
        from algorithms.cloud_greedy import Cloud

        agent = Cloud()
    elif name == "NextView":
        from algorithms.next_view import NextView

        agent = NextView()
    elif name in ("Frontier", "NearestFrontier", "UtilityFrontier"):
        from algorithms.voxel_frontier import Frontier, NearestFrontier, UtilityFrontier

        agent = {
            cls.__name__: cls for cls in (Frontier, NearestFrontier, UtilityFrontier)
        }[name]()
    else:
        parser.error("unknown controller")
    print(verify(args.path, agent), "commands reproduced")
