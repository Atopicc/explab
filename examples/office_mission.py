"""Whole-office evaluation. Only the evaluator sees the ground truth grid."""

import base64
import re
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation

from .office import START, raster


def reachable(walls, start):
    # Use 5 cm subcells for the same square 25 cm inflation as Office.blocked.
    fine = np.repeat(np.repeat(walls, 2, axis=0), 2, axis=1)
    safe = ~ndimage.maximum_filter(fine, size=11, mode="constant", cval=True)
    labels, _ = ndimage.label(safe)
    x, y = (np.asarray(start[:2]) * 20).astype(int)
    assert labels[y, x]
    return (
        (labels == labels[y, x])
        .reshape(*[n for d in walls.shape for n in (d, 2)])
        .any((1, 3))
    )


def beams(packet):
    """World XY rays in a near-horizontal band of the actual planner sensor."""
    if len(packet) == 9:
        packet = packet[:8]
    a = np.frombuffer(base64.b64decode(packet[-1]), "<f4")
    if len(packet) == 8:
        p, q = packet[2:4]
        u, v = np.meshgrid(np.arange(160), np.arange(54, 67, 6))
        ranges = a.reshape(120, 160)[v, u].ravel()
        dirs = np.column_stack(
            [np.ones(u.size), (80 - u.ravel()) / 80, (60 - v.ravel()) / 80]
        )
        mount = [0.13233, 0, 0.26078]
    else:
        (_, p, q), nx, ny, x0, dx, y0, dy = packet[7:-1]
        u, v = np.meshgrid(x0 + np.arange(nx) * dx, y0 + np.arange(ny) * dy)
        take = abs(v) < 0.08
        u, v = u[take], v[take]
        ranges = a.reshape(ny, nx)[take]
        dirs = np.column_stack(
            [np.cos(u) * np.cos(v), np.sin(u) * np.cos(v), np.sin(v)]
        )
        mount = [0.12, 0.03, 0.322]
    rot = Rotation.from_quat(q)
    origin = (p + rot.apply(mount))[:2]
    xy = rot.apply(dirs)[:, :2]
    scale = np.linalg.norm(xy, axis=1)
    valid = np.isfinite(ranges) & (ranges > 0.3) & (scale > 0.1)
    return origin, xy[valid] / scale[valid, None], ranges[valid] * scale[valid]


class Coverage:
    def __init__(self):
        self.mask = reachable(raster(), START)
        self.total = int(self.mask.sum())
        self.seen = np.zeros_like(self.mask)
        self.samples = np.arange(0, 8.001, 0.05)

    def update(self, packet):
        origin, dirs, lengths = beams(packet)
        rr, ss = np.nonzero(self.samples[None, :] < lengths[:, None])
        cells = ((origin + dirs[rr] * self.samples[ss, None]) * 10).astype(int)
        x, y = cells.T
        valid = (x >= 0) & (x < 600) & (y >= 0) & (y < 470)
        self.seen[y[valid], x[valid]] = True
        return int(np.count_nonzero(self.seen & self.mask))


class Mission:
    def __init__(self, out):
        self.coverage = Coverage()
        self.log = (Path(out) / "launch.log").open("rb")
        self.finished = None
        self.history = []
        self.out = out

    def update(self, packet, distance):
        count = self.coverage.update(packet)
        t = packet[0] * 1e-9
        self.history.append((t, count, *packet[2][:2]))
        for line in self.log.readlines():
            if b"from FINISH to " in line and b"to FINISH" not in line:
                self.finished = None
            elif self.finished is None and re.search(
                rb"(to FINISH|Exploration completed, returning home|finish exploration\.|Exploration finished|Finish exploration:|\]: Finished\.)",
                line,
            ):
                self.finished = t
        if len(self.history) % 50 == 1:
            print(
                f"{t - self.history[0][0]:.1f}s  {distance:.2f}m  {100 * count / self.coverage.total:.3f}%  {np.round(packet[2], 2)}",
                flush=True,
            )
        reason = None
        if count == self.coverage.total:
            reason = "covered"
        elif self.finished is not None and t - self.finished >= 8:
            reason = "planner_finish"
        elif (
            len(self.history) >= 150
            and np.ptp(np.array(self.history[-150:])[:, 2:], axis=0).max() < 0.5
        ):
            reason = "stationary"
        return count, reason
