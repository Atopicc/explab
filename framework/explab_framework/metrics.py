import numpy as np
from scipy.ndimage import label
from scipy.spatial import cKDTree

from .sim import raycast


def traverse(o, d, r):
    """Vectorized DDA. Sample open intervals between sorted plane events."""
    if not len(o):
        return set()
    o = o.astype(float) * 4
    d = d.astype(float) * 4
    n = int(np.ceil(np.max(np.abs(d) * r[:, None]))) + 1
    positive = d > 0
    first = np.where(positive, np.floor(o) + 1, np.ceil(o) - 1)
    planes = first[:, :, None] + np.sign(d)[:, :, None] * np.arange(n)
    with np.errstate(divide="ignore", invalid="ignore"):
        times = ((planes - o[:, :, None]) / d[:, :, None]).reshape(len(o), -1)
    times = np.where((times > 0) & (times < r[:, None]), times, r[:, None])
    t = np.sort(np.column_stack((np.zeros(len(o)), times, r)), axis=1)
    rows, cols = np.where(np.diff(t) > 1e-7)
    mid = (t[rows, cols] + t[rows, cols + 1]) * 0.5
    pts = np.floor(o[rows] + d[rows] * mid[:, None]).astype(int)
    return set(map(tuple, pts.tolist()))


def downsample(points, cell=0.1):
    _, i = np.unique(np.floor(points / cell), axis=0, return_index=True)
    return points[i]


def nearest(points, queries):
    return cKDTree(points).query(queries)


class Evaluator:
    def __init__(self, sim):
        self.w = sim.w
        shape = tuple((self.w.size * 4).astype(int))
        p = (np.indices(shape).reshape(3, -1).T + 0.5) / 4
        occupied = np.zeros(len(p), bool)
        for lo, hi in self.w.padded:
            occupied |= ((p >= lo) & (p <= hi)).all(1)
        labels, _ = label((~occupied).reshape(shape))
        idx = labels[tuple((sim.p * 4).astype(int))]
        if not idx:
            raise ValueError("no reachable cells at start")
        self.target = set(map(tuple, np.argwhere(labels == idx).tolist()))
        self.seen = set()

    def update(self, s):
        truth, _, valid = raycast(self.w.mesh, s.origins, s.directions, s.max_range)
        v = (
            s.valid
            & valid
            & np.isfinite(s.ranges_m)
            & (s.ranges_m >= 0)
            & np.isclose(np.linalg.norm(s.directions, axis=1), 1, atol=1e-5)
        )
        cells = traverse(
            s.origins[v], s.directions[v], np.minimum(truth, s.ranges_m)[v]
        )
        self.seen.update(self.target & cells)
        return len(self.seen) / len(self.target)
