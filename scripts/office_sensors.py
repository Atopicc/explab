"""Lidar preprocessing shared by the office ROS workers. No reference map."""

import numpy as np


def hits(ranges, maximum):
    """Require support from at least one adjacent azimuth at the same elevation."""
    valid = np.isfinite(ranges) & (ranges > 0.45) & (ranges < maximum)
    r = np.where(valid, ranges, 0.0)
    tolerance = 0.10 + 0.04 * r
    return valid & (
        (abs(r - np.roll(r, 1, axis=1)) < tolerance)
        | (abs(r - np.roll(r, -1, axis=1)) < tolerance)
    )


def settings(values, overrides):
    for key, value in overrides.items():
        if key not in values or type(value) is not type(values[key]):
            raise ValueError(f"Unknown parameter or mismatched type {key}")
        if type(value) not in (int, float) or not np.isfinite(value) or value <= 0:
            raise ValueError(f"Expected positive finite parameter {key}")
        values[key] = value


class DisplayCloud:
    """Accumulate endpoint voxels and erase them when a later ray crosses them."""

    def __init__(self, resolution=0.12):
        self.resolution = resolution
        self.cells = set()

    def update(self, origin, points):
        rays = points - origin
        lengths = np.linalg.norm(rays, axis=1)
        # One beam per endpoint voxel. Stop before the hit to avoid erasing walls.
        ends = np.floor(points / self.resolution).astype(np.int32)
        _, ids = np.unique(ends, axis=0, return_index=True)
        for group in np.array_split(ids, 1 + len(ids) // 1000):
            if not len(group):
                continue
            dist = lengths[group]
            step = np.arange(0, dist.max(), self.resolution * 0.7)
            i, j = np.nonzero(step[None, :] < dist[:, None] - self.resolution * 1.5)
            sample = origin + rays[group[i]] * (step[j] / dist[i])[:, None]
            free = np.floor(sample / self.resolution).astype(np.int32)
            self.cells.difference_update(map(tuple, free))
        self.cells.update(
            map(tuple, ends[(points[:, 2] > 0.12) & (points[:, 2] < 2.85)])
        )
        return (
            np.asarray(list(self.cells), dtype="<f4").reshape(-1, 3) + 0.5
        ) * self.resolution
