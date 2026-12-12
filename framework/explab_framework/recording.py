"""Read-only adapters for recorded ROS data. No command publisher."""

import numpy as np
from explab import RangeScan
from scipy.spatial.transform import Rotation


def depth_image(msg):
    code = {"16UC1": "u2", "32FC1": "f4"}.get(msg.encoding)
    if code is None:
        raise ValueError("unsupported depth encoding")
    dtype = np.dtype((">" if msg.is_bigendian else "<") + code)
    if msg.step < msg.width * dtype.itemsize or msg.width <= 0 or msg.height <= 0:
        raise ValueError("bad shape")
    z = np.ndarray(
        (msg.height, msg.width),
        dtype=dtype,
        buffer=memoryview(msg.data),
        strides=(msg.step, dtype.itemsize),
    ).astype("f")
    if code == "u2":
        z *= 0.001
    z[~np.isfinite(z) | (z <= 0)] = np.nan
    return z


def project(z, K, position, quat, stamp, limit=3.0, stride=1):
    """Optical +Z forward, +X right, +Y down. Pose is the camera FLU frame in ENU."""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    if min(fx, fy) <= 0 or not np.isfinite([fx, fy, cx, cy]).all() or stride < 1:
        raise ValueError("invalid calibration")
    if (
        not np.isclose(np.linalg.norm(quat), 1, atol=1e-4)
        or not np.isfinite(position).all()
    ):
        raise ValueError("invalid pose")
    y, x = np.mgrid[0 : z.shape[0] : stride, 0 : z.shape[1] : stride]
    d = np.stack([np.ones_like(x), -(x - cx) / fx, -(y - cy) / fy], -1).reshape(-1, 3)
    n = np.linalg.norm(d, axis=1)
    r = z[::stride, ::stride].ravel() * n
    d = Rotation.from_quat(quat).apply(d / n[:, None]).astype("f")
    valid = np.isfinite(r) & (r > 0)
    hit = valid & (r <= limit)
    return RangeScan(
        np.broadcast_to(np.asarray(position, "f"), d.shape),
        d,
        np.where(hit, r, limit).astype("f"),
        hit,
        valid,
        stamp,
        limit,
    )


def stamp_ns(msg):
    s = msg.header.stamp
    return s.sec * 10**9 + s.nanosec


def read_tracks(path, topic):
    from rosbags.highlevel import AnyReader

    rows = []
    frames = set()
    with AnyReader([path]) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        if not connections:
            raise ValueError(f"no {topic} in {path}")
        for c, _, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, c.msgtype)
            if c.msgtype == "nav_msgs/msg/Odometry":
                pose = msg.pose.pose
            elif c.msgtype == "geometry_msgs/msg/PoseStamped":
                pose = msg.pose
            else:
                raise ValueError(c.msgtype)
            frames.add(msg.header.frame_id)
            p, q = pose.position, pose.orientation
            row = [stamp_ns(msg), p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            if not np.isfinite(row).all() or not np.isclose(
                np.linalg.norm(row[4:]), 1, atol=0.001
            ):
                raise ValueError("invalid pose")
            if rows and row[0] <= rows[-1][0]:
                raise ValueError("clock reset or duplicate stamp")
            rows.append(row)
    if len(rows) < 2 or len(frames) != 1 or "" in frames:
        raise ValueError("need two samples in a single frame")
    xyz = np.array([x[1:4] for x in rows])
    duration = (rows[-1][0] - rows[0][0]) * 1e-9
    return rows, {
        "topic": topic,
        "frame": frames.pop(),
        "messages": len(rows),
        "duration_s": duration,
        "frequency_hz": (len(rows) - 1) / duration,
        "distance_m": float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
        "coverage": None,
        "collision": None,
        "mode": "open-loop trajectory",
    }
