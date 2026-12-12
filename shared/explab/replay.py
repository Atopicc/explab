import numpy as np

from . import Observation, Pose, RangeScan, RobotState


def replay(data, agent):
    actions = []
    for i, r in enumerate(data["ranges"]):
        if data["reset"][i]:
            controller = agent()
        p = data["position"][i]
        pose = Pose(p, data["quat"][i], i * 200000000)
        d = data["directions"][i]
        scan = RangeScan(
            np.broadcast_to(p.astype("f"), d.shape),
            d,
            r,
            data["hit"][i],
            data["valid"][i],
            pose.stamp_ns,
            3.0,
        )
        if (
            d.shape != (153, 3)
            or r.shape != (153,)
            or not np.isfinite(r).all()
            or not np.isfinite(d).all()
        ):
            raise ValueError("invalid observation")
        cmd = controller(Observation(RobotState(pose), scan))
        actions.append(
            [*cmd.linear_enu_mps.tolist(), cmd.yaw_rate_radps, len(controller.history)]
        )
    return actions
