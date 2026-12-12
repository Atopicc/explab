"""Geometry and sensor conventions for the isolated ROS planners."""

import numpy as np

from .sim import World, raycast


def rooms(seed):
    w = World("two_rooms", seed)
    scale = np.array([4, 4, 1])
    w.mesh *= scale
    w.size = w.size * scale
    w.padded = w.mesh + np.array([[-0.25], [0.25]])
    return w


def lidar():
    a, b = np.meshgrid(np.deg2rad(np.arange(360)), np.deg2rad(np.linspace(-25, 15, 16)))
    return np.stack(
        (np.cos(a) * np.cos(b), np.sin(a) * np.cos(b), np.sin(b)), axis=-1
    ).reshape(-1, 3)


def camera():
    u, v = np.meshgrid((np.arange(160) - 80) / 80, (np.arange(120) - 60) / 80)
    d = np.column_stack((u.ravel(), v.ravel(), np.ones(u.size)))
    return d / np.linalg.norm(d, axis=1)[:, None]


def depth(mesh, p, rotation, dirs):
    distances, hit, _ = raycast(mesh, p, dirs @ rotation.T, 8.0)
    axial = np.where(hit, distances * dirs[:, 2], 8.0)
    return np.rint(1000 * axial).astype("<u2").reshape(120, 160)


def ground_step(world, p, target, dt):
    delta = np.asarray(target) - p
    delta[2] = 0
    length = np.linalg.norm(delta)
    if length < 0.12:
        return p, False
    q = p + delta * min(1, dt / length)
    if world.blocked(p, q):
        return p, True
    return q, False
