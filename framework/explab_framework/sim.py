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


def triangles(boxes):
    """Triangulate the six faces of each solid, in world coordinates."""
    import itertools

    corners = np.array(list(itertools.product([0, 1], repeat=3)))
    faces = []
    for i in range(3):
        for side in range(2):
            ids = np.where(corners[:, i] == side)[0]
            faces.extend(ids[[0, 1, 2, 1, 3, 2]])
    return np.concatenate(
        [lo + corners[faces] * (hi - lo) for lo, hi in boxes]
    ).reshape(-1, 3, 3)


def triangle_distances(mesh, o, d):
    # Two-sided Möller–Trumbore, chunk both axes to bound scratch memory.
    result = np.full(len(o), np.inf)
    for i in range(0, len(o), 256):
        dirs = d[i : i + 256, None]
        best = result[i : i + 256]
        for j in range(0, len(mesh), 512):
            a, b, c = mesh[j : j + 512].transpose(1, 0, 2)
            e1, e2 = b - a, c - a
            h = np.cross(dirs, e2)
            det = (e1 * h).sum(-1)
            inv = np.divide(1.0, det, where=np.abs(det) > 1e-12, out=np.zeros_like(det))
            rel = o[i : i + 256, None] - a
            u = inv * (rel * h).sum(-1)
            q = np.cross(rel, e1)
            v = inv * (dirs * q).sum(-1)
            t = inv * (e2 * q).sum(-1)
            keep = (u >= -1e-10) & (v >= -1e-10) & (u + v <= 1 + 1e-10) & (t > 1e-6)
            np.minimum(best, np.where(keep, t, np.inf).min(1), out=best)
    return result


def raycast(mesh, origins, directions, max_range):
    mesh = np.asarray(mesh, float)
    d = np.asarray(directions, float)
    o = np.broadcast_to(np.asarray(origins, float), d.shape)
    if d.ndim != 2 or d.shape[1] != 3 or not np.isfinite(max_range) or max_range <= 0:
        raise ValueError("invalid rays or maximum range")
    n = np.linalg.norm(d, axis=1)
    valid = np.isfinite(o).all(-1) & np.isfinite(n) & (n > 1e-9)
    o = np.where(valid[:, None], o, 0)
    d = np.where(valid[:, None], d, 0) / np.where(valid, n, 1)[:, None]
    if mesh.shape[1:] == (3, 3):
        t = triangle_distances(mesh, o, d)
    elif mesh.shape[1:] == (2, 3) and len(mesh):
        a, b = intervals(mesh, o, d)
        t = np.where((a <= b) & (a > 1e-6), a, np.inf).min(1)
    else:
        raise ValueError("expected boxes or triangles")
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
        self.noise_rng, self.dropout_rng = map(
            np.random.default_rng, np.random.SeedSequence(w.seed).spawn(2)
        )

    def scan(
        self,
        limit=3.0,
        dropout=0.0,
        noise=0.0,
        mode="camera",
        rotation=None,
        offset=None,
    ):
        if not 0 <= dropout <= 1 or not np.isfinite(noise) or noise < 0:
            raise ValueError("noise or dropout")
        d = beams(self.yaw, mode)
        origin = self.p
        if rotation is not None or offset is not None:
            R = np.eye(3) if rotation is None else np.asarray(rotation, float)
            x = np.zeros(3) if offset is None else np.asarray(offset, float)
            if (
                R.shape != (3, 3)
                or not np.allclose(R.T @ R, np.eye(3))
                or not np.isclose(np.linalg.det(R), 1)
            ):
                raise ValueError("invalid sensor rotation")
            if x.shape != (3,) or not np.isfinite(x).all():
                raise ValueError("invalid sensor offset")
            c, s = np.cos(self.yaw), np.sin(self.yaw)
            body = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            origin = self.p + body @ x
            if self.w.blocked(self.p, origin):
                raise ValueError("offset outside clear volume")
            d = (beams(0, mode) @ R.T @ body.T).astype("f")
        o = np.broadcast_to(origin.astype("f"), d.shape)
        r, h, v = raycast(self.w.mesh, o, d, limit)
        if dropout:
            v &= self.dropout_rng.random(len(v)) >= dropout
        if noise:
            r[h] = np.clip(r[h] + self.noise_rng.normal(0, noise, h.sum()), 0, limit)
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
