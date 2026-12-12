"""Axis-aligned scenes. A mesh stores solid boxes and six exterior slabs."""

import numpy as np
from explab import Observation, Pose, RangeScan, RobotState


def intervals(boxes, o, d):
    o = np.asarray(o, float).reshape(-1, 1, 3)
    d = np.asarray(d, float).reshape(-1, 1, 3)
    a, b = (boxes.transpose(1, 0, 2)[:, None] - o) / np.where(d == 0, 1, d)
    near = np.where(d == 0, np.where(a <= 0, -np.inf, np.inf), np.minimum(a, b))
    far = np.where(d == 0, np.where(b >= 0, np.inf, -np.inf), np.maximum(a, b))
    return near.max(-1), far.min(-1)


def raycast(mesh, origins, directions, max_range):
    d = np.asarray(directions, float)
    n = np.linalg.norm(d, axis=1)
    valid = np.isfinite(origins).all(-1) & np.isfinite(n) & (n > 1e-9)
    a, b = intervals(mesh, origins, d / np.where(valid, n, 1)[:, None])
    t = np.where((a <= b) & (a > 1e-6), a, np.inf).min(1)
    hit = valid & (t <= max_range)
    return np.where(hit, t, max_range).astype("f"), hit, valid


class World:
    size = np.array([6.0, 4.0, 3.0])

    def __init__(self, name, seed):
        self.name, self.seed = name, seed
        rng = np.random.default_rng(seed)
        boxes = []
        if name == "two_rooms":
            gap = rng.uniform(0.74, 0.95)
            boxes = [
                [[2.95, 0, 0], [3.05, 2 - gap, 3]],
                [[2.95, 2 + gap, 0], [3.05, 4, 3]],
                [[2.95, 2 - gap, 2.5], [3.05, 2 + gap, 3]],
            ]
        elif name == "shelves":
            boxes = [
                [[2, 0.5, 0], [2.5, 1, 3]],
                [[3, 2, 0], [4, 3, 1]],
                [[4, 0.5, 1.8], [5, 2, 2.1]],
            ]
        elif name != "empty":
            raise ValueError(name)
        for i in range(3):
            lo, hi = np.zeros(3), self.size.copy()
            lo[i] = -1
            hi[i] = 0
            boxes.append([lo, hi])
            lo, hi = np.zeros(3), self.size.copy()
            lo[i] = hi[i]
            hi[i] += 1
            boxes.append([lo, hi])
        self.mesh = np.array(boxes)
        self.padded = self.mesh + np.array([[-0.25], [0.25]])

    def blocked(self, p, q):
        a, b = intervals(self.padded, p, np.subtract(q, p))
        return bool(np.any(np.maximum(a, 0) <= np.minimum(b, 1)))


def beams(yaw, mode="camera"):
    u, v = np.meshgrid(np.linspace(-1.3, 1.3, 17), np.linspace(-0.9, 0.9, 9))
    if mode == "camera":
        d = np.stack([np.ones_like(u), u, v], -1).reshape(-1, 3)
    elif mode == "lidar":
        a = u * np.pi / 1.3
        d = np.stack(
            [np.cos(a) * np.cos(v), np.sin(a) * np.cos(v), np.sin(v)], -1
        ).reshape(-1, 3)
    else:
        raise ValueError(mode)
    c, s = np.cos(yaw), np.sin(yaw)
    return (
        d
        / np.linalg.norm(d, axis=1, keepdims=True)
        @ [[c, s, 0], [-s, c, 0], [0, 0, 1]]
    ).astype("f")


def clip(v, m):
    return v * min(1, m / max(np.linalg.norm(v), 1e-12))


class Sim:
    def __init__(self, w, start=(1.0, 2.0, 1.5)):
        self.w = w
        self.p = np.array(start, float)
        if (
            not np.isfinite(self.p).all()
            or (self.p < 0).any()
            or (self.p > w.size).any()
            or w.blocked(start, start)
        ):
            raise ValueError("invalid start")
        self.v = np.zeros(3)
        self.yaw = self.tick = self.distance = 0
        self.collision = False
        self.rng = np.random.default_rng(w.seed)

    def scan(self, limit=3.0, dropout=0.0, noise=0.0, mode="camera"):
        d = beams(self.yaw, mode)
        o = np.broadcast_to(self.p.astype("f"), d.shape)
        r, h, v = raycast(self.w.mesh, o, d, limit)
        if dropout:
            v &= self.rng.random(len(v)) >= dropout
        if noise:
            r[h] = np.clip(r[h] + self.rng.normal(0, noise, h.sum()), 0, limit)
        return RangeScan(o, d, r, h & v, v, self.tick * 200000000, limit)

    def observe(self, **kwargs):
        s = self.scan(**kwargs)
        pose = Pose(
            self.p.copy(),
            np.array([0, 0, np.sin(self.yaw / 2), np.cos(self.yaw / 2)]),
            s.stamp_ns,
        )
        return Observation(RobotState(pose, self.v.copy()), s)

    def step(self, velocity, yaw_rate):
        if self.collision:
            raise RuntimeError("terminated")
        v = np.asarray(velocity, float)
        if v.shape != (3,) or not np.isfinite(v).all() or not np.isfinite(yaw_rate):
            raise ValueError("bad command")
        self.v += clip(clip(v, 1) - self.v, 0.4)
        q = self.p + 0.2 * self.v
        self.collision = self.w.blocked(self.p, q)
        if self.collision:
            self.v.fill(0)
        else:
            self.distance += np.linalg.norm(q - self.p)
            self.p = q
        self.tick += 1
        self.yaw += 0.2 * np.clip(yaw_rate, -2, 2)
