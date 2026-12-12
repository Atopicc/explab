"""Local receding-horizon NBV variant with a discrete random tree."""

import numpy as np
from explab import VelocityCommand
from explab_framework.metrics import traverse
from scipy.ndimage import binary_erosion


class NextView:
    def __init__(self, seed=0):
        self.rng = np.random.default_rng(seed)
        self.free = set()
        self.occupied = set()
        self.target = None
        self.yaw = 0.0
        self.visits = {}
        # Sparse camera rays at eight yaw angles. Distances are in voxel units.
        u, v = np.meshgrid(np.linspace(-1.3, 1.3, 9), np.linspace(-0.9, 0.9, 5))
        rays = np.column_stack((np.ones(u.size), u.ravel(), v.ravel()))
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        offsets = []
        for angle in np.arange(8) * np.pi / 4:
            c, s = np.cos(angle), np.sin(angle)
            rotated = rays @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
            offsets.append(
                np.rint(rotated[:, None, :] * np.arange(1, 13)[None, :, None]).astype(
                    int
                )
            )
        self.offsets = np.array(offsets)

    def plan(self, grid, safe, src, lo):
        # Each edge spans at most three free voxels along a coordinate axis.
        # Score first unknown cells, stopping at any occupied or unknown cell.
        eligible = np.argwhere(safe)
        if len(eligible) < 2 or not safe[tuple(src)]:
            return None
        nodes = [src]
        keys = {tuple(src)}
        parents = [0]
        yaw = [0]
        seen = [set()]
        score = [0.0]
        lengths = [0.0]
        for sample in eligible[self.rng.integers(len(eligible), size=96)]:
            parent = int(np.argmin(np.sum((np.array(nodes) - sample) ** 2, axis=1)))
            delta = sample - nodes[parent]
            axis = int(np.argmax(abs(delta)))
            step = np.zeros(3, int)
            step[axis] = np.sign(delta[axis])
            node = nodes[parent]
            for _ in range(min(abs(delta[axis]), 3)):
                if not safe[tuple(node + step)]:
                    break
                node = node + step
            if tuple(node) in keys:
                continue
            keys.add(tuple(node))
            length = lengths[parent] + np.linalg.norm(node - nodes[parent])
            view = int(self.rng.integers(8))
            rays = node + self.offsets[view]
            samples = grid[tuple(np.moveaxis(rays, -1, 0))]
            i = np.arange(len(rays))
            j = np.argmax(samples != 1, axis=1)
            cells = set(map(tuple, rays[i, j][samples[i, j] == 0].tolist()))
            gain = len(cells - seen[parent]) / (
                1 + self.visits.get(tuple(node + lo), 0)
            )
            score.append(score[parent] + gain * np.exp(-length / 7))
            nodes.append(node)
            yaw.append(view * np.pi / 4)
            parents.append(parent)
            lengths.append(length)
            seen.append(seen[parent] | cells)
            if len(nodes) >= 48:
                break
        best = int(np.argmax(score))
        if best == 0:
            return None
        while parents[best] != 0:
            best = parents[best]
        self.yaw = yaw[best]
        return nodes[best] + lo

    def __call__(self, obs):
        s = obs.scan
        valid = s.valid
        self.free.update(
            traverse(s.origins[valid], s.directions[valid], s.ranges_m[valid])
        )
        hits = s.points() + 1e-4 * s.directions[s.hit & valid]
        self.occupied.update(map(tuple, np.floor(hits * 4).astype(int).tolist()))
        self.free.difference_update(self.occupied)
        p = obs.state.pose.position_m
        stop = VelocityCommand(np.zeros(3, "f"), 1.8)
        if not self.free:
            return stop
        src = np.floor(p * 4).astype(int)
        cells = np.array(list(self.free | self.occupied))
        lo = cells.min(0) - 14
        grid = np.zeros(cells.max(0) - lo + 15, dtype=np.int8)
        for value, points in [(1, self.free), (2, self.occupied)]:
            if points:
                grid[tuple((np.array(list(points)) - lo).T)] = value
        safe = binary_erosion(grid == 1, structure=np.ones((3, 3, 3)))
        if self.target is not None and not safe[tuple(self.target - lo)]:
            self.target = None
        if self.target is None:
            self.target = self.plan(grid, safe, src - lo, lo)
            if self.target is None:
                return stop
        delta = (self.target + 0.5) / 4 - p
        f = s.directions[76]
        err = self.yaw - np.arctan2(f[1], f[0])
        err = float(np.arctan2(np.sin(err), np.cos(err)))
        if np.linalg.norm(delta) < 0.09:
            delta = np.zeros(3)
            if abs(err) < 0.16:
                key = tuple(self.target)
                self.visits[key] = self.visits.get(key, 0) + 1
                self.target = None
        return VelocityCommand(
            (3 * delta).astype("f"), float(np.clip(3 * err, -1.8, 1.8))
        )
