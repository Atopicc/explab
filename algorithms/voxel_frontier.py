import networkx as nx
import numpy as np
from explab import VelocityCommand
from explab_framework.metrics import traverse
from scipy.ndimage import binary_dilation, binary_erosion


class Frontier:
    def __init__(self):
        self.free = set()
        self.occupied = set()
        self.path = []

    def __call__(self, obs):
        s = obs.scan
        v = s.valid
        self.free.update(traverse(s.origins[v], s.directions[v], s.ranges_m[v]))
        self.occupied.update(
            map(
                tuple,
                np.floor((s.points() + 1e-4 * s.directions[s.hit & v]) * 4)
                .astype(int)
                .tolist(),
            )
        )
        self.free.difference_update(self.occupied)
        p = obs.state.pose.position_m
        src = tuple(np.floor(p * 4).astype(int))
        stop = VelocityCommand(np.zeros(3, "f"), 1.8)
        if not self.free:
            return stop
        lo = np.min(list(self.free), 0) - 2
        shape = np.max(list(self.free), 0) - lo + 3
        grid = np.zeros(shape, bool)
        grid[tuple((np.array(list(self.free)) - lo).T)] = True
        known = grid.copy()
        for x in self.occupied:
            j = x - lo
            if (j >= 0).all() and (j < shape).all():
                known[tuple(j)] = True
        safe = binary_erosion(grid, structure=np.ones((3, 3, 3)))
        walk = set(map(tuple, (np.argwhere(safe) + lo).tolist()))
        if src not in walk:
            return stop
        if not self.path or not set(self.path) <= walk:
            front = grid & binary_dilation(~known)
            goals = set(
                map(
                    tuple,
                    (
                        np.argwhere(safe & binary_dilation(front, iterations=2)) + lo
                    ).tolist(),
                )
            )
            g = nx.Graph()
            g.add_nodes_from(walk)
            for a in walk:
                for i in range(3):
                    b = list(a)
                    b[i] += 1
                    if tuple(b) in walk:
                        g.add_edge(a, tuple(b))
            options = goals & nx.node_connected_component(g, src)
            if not options:
                return stop
            goal = max(
                sorted(options),
                key=lambda x: (
                    np.linalg.norm(np.subtract(x, src)) - 0.6 * abs(x[2] - src[2])
                ),
            )
            self.path = nx.astar_path(
                g,
                src,
                goal,
                heuristic=lambda a, b: sum(abs(i - j) for i, j in zip(a, b)),
            )[1:]
        while self.path:
            delta = (np.array(self.path[0]) + 0.5) / 4 - p
            if np.linalg.norm(delta) > 0.09:
                f = s.directions[76]
                return VelocityCommand(
                    (delta * 3).astype("f"),
                    float(np.arctan2(f[0] * delta[1] - f[1] * delta[0], f @ delta)),
                )
            self.path.pop(0)
        return stop
