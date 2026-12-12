"""X500 depth observations and velocity limits for local Gazebo SITL."""

import numpy as np
from explab import Observation, Pose, RangeScan, RobotState
from scipy.spatial.transform import Rotation

from .sim import clip


def observe(packet):
    ts, pt, p, q, ned, rays, depth = packet
    if abs(pt - ts) > 75000000:
        raise ValueError("stale pose")
    rot = Rotation.from_quat(q)
    rays = np.asarray(rays)
    scale = np.linalg.norm(rays, axis=1)
    d = rot.apply(rays / scale[:, None]).astype("f")
    origin = np.asarray(p) + rot.apply([0.13233, 0, 0.26078])
    r = np.asarray(depth) * scale
    valid = np.isfinite(r) & (r > 0)
    scan = RangeScan(
        np.broadcast_to(origin.astype("f"), d.shape),
        d,
        np.where(valid, np.minimum(r, 3), 3).astype("f"),
        valid & (r <= 3),
        valid,
        ts,
        3.0,
    )
    v = np.array([ned[1], ned[0], -ned[2]])
    if not valid.any() or not np.isfinite(np.r_[p, v]).all():
        raise ValueError("invalid observation")
    return Observation(RobotState(Pose(np.array(p), np.array(q), ts), v), scan)


def limit(cmd, p, size=(6, 4, 3)):
    v = clip(np.asarray(cmd.linear_enu_mps, dtype=float), 0.55)
    # Slow down toward the edges of the benchmark volume.
    v = np.clip(
        v,
        np.minimum(0, np.array([0.65, 0.65, 0.85]) - p),
        np.maximum(0, np.asarray(size) - [0.65, 0.65, 0.95] - p),
    )
    return np.r_[v, np.clip(cmd.yaw_rate_radps, -1.8, 1.8)]


def launch_clearance(agent):
    """Known 1 m launch cube centered on (1,2,1.5). Excluded from measured gain."""
    if hasattr(agent, "free"):
        cells = np.indices((4, 4, 4)).reshape(3, -1).T + [2, 6, 4]
        agent.free.update(map(tuple, cells))
    return agent
