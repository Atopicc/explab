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
    args = parser.parse_args()
    import json

    name = json.loads((args.path / "manifest.json").read_text())["agent"]
    if name == "Cloud":
        from algorithms.cloud_greedy import Cloud

        agent = Cloud()
    elif name == "Frontier":
        from algorithms.voxel_frontier import Frontier

        agent = Frontier()
    else:
        parser.error("supported controllers are Cloud and Frontier")
    print(verify(args.path, agent), "commands reproduced")
