"""Shared static mesh, independent positions, velocities and reset flags."""

import time

import numpy as np
import warp as wp

from .sim import beams


@wp.func
def limited(v: wp.vec3, cap: float):
    return v * wp.min(1.0, cap / wp.max(wp.length(v), 1.0e-8))


@wp.kernel
def move(
    pos: wp.array(dtype=wp.vec3),
    vel: wp.array(dtype=wp.vec3),
    cmd: wp.array(dtype=wp.vec3),
    reset: wp.array(dtype=int),
    boxes: wp.array(dtype=wp.vec3),
    collision: wp.array(dtype=int),
):
    i = wp.tid()
    if reset[i] != 0:
        pos[i] = wp.vec3(1.0, 2.0, 1.5)
        vel[i] = wp.vec3(0.0)
        collision[i] = 0
    if collision[i] != 0:
        return
    v = vel[i] + limited(limited(cmd[i], 1.0) - vel[i], 0.4)
    delta = 0.2 * v
    for j in range(boxes.shape[0] // 2):
        a = float(0.0)
        b = float(1.0)
        for k in range(3):
            lo = boxes[2 * j][k] - pos[i][k]
            hi = boxes[2 * j + 1][k] - pos[i][k]
            if delta[k] == 0.0:
                if lo > 0.0 or hi < 0.0:
                    b = -1.0
            else:
                x = lo / delta[k]
                y = hi / delta[k]
                a = wp.max(a, wp.min(x, y))
                b = wp.min(b, wp.max(x, y))
        if a <= b:
            collision[i] = 1
            vel[i] = wp.vec3(0.0)
            return
    pos[i] = pos[i] + delta
    vel[i] = v


@wp.kernel
def cast(
    mesh: wp.uint64,
    p: wp.array(dtype=wp.vec3),
    dirs: wp.array2d(dtype=wp.vec3),
    hit: wp.array2d(dtype=int),
    ranges: wp.array2d(dtype=float),
):
    i, j = wp.tid()
    q = wp.mesh_query_ray(mesh, p[i], dirs[i, j], 3.000001)
    hit[i, j] = 0
    ranges[i, j] = 3.0
    if q.result and q.t > 1.0e-6 and q.t <= 3.0:
        hit[i, j] = 1
        ranges[i, j] = q.t


class Batch:
    def __init__(self, w, n):
        if (
            n < 1
            or w.mesh.shape[1:] != (2, 3)
            or not np.isfinite(w.mesh).all()
            or not (w.mesh[:, 0] < w.mesh[:, 1]).all()
        ):
            raise ValueError("expected positive batch and finite solid boxes")
        self.n = n
        self.device = "cuda:0"
        from .sim import triangles

        vertices = triangles(w.mesh).reshape(-1, 3)
        idx = np.arange(len(vertices))
        self.mesh = wp.Mesh(self.array(vertices), self.array(idx, wp.int32))
        self.boxes = self.array(w.padded.reshape(-1, 3))
        self.p = self.array(np.tile([1, 2, 1.5], (n, 1)))
        self.v = self.array(np.zeros((n, 3)))
        self.c = self.array(np.zeros(n), wp.int32)
        self.d = self.array(np.tile(beams(0), (n, 1, 1)))
        self.h = wp.empty((n, 153), dtype=int, device=self.device)
        self.r = wp.empty((n, 153), dtype=float, device=self.device)

    def array(self, data, dtype=wp.vec3):
        return wp.array(np.asarray(data), dtype=dtype, device=self.device)

    def step(self, cmd, reset, directions=None):
        if (
            np.shape(cmd) != (self.n, 3)
            or np.shape(reset) != (self.n,)
            or not np.isfinite(cmd).all()
        ):
            raise ValueError("invalid batched command")
        if directions is not None and (
            np.shape(directions) != (self.n, 153, 3)
            or not np.allclose(np.linalg.norm(directions, axis=2), 1, atol=1e-5)
        ):
            raise ValueError("expected unit ray directions")
        start = time.perf_counter()
        commands = self.array(cmd)
        mask = self.array(reset, wp.int32)
        if directions is not None:
            self.d = self.array(directions)
        wp.synchronize_device(self.device)
        self.upload = time.perf_counter() - start
        wp.launch(
            move,
            self.n,
            [
                self.p,
                self.v,
                commands,
                mask,
                self.boxes,
                self.c,
            ],
            device=self.device,
        )
        wp.launch(
            cast,
            (self.n, 153),
            [self.mesh.id, self.p, self.d, self.h, self.r],
            device=self.device,
        )
        wp.synchronize_device(self.device)

        start = time.perf_counter()
        result = (
            self.p.numpy(),
            self.h.numpy().astype(bool),
            self.r.numpy(),
            self.c.numpy(),
        )
        self.transfer = time.perf_counter() - start
        return result
