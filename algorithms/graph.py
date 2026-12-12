import numpy as np

try:
    from .cloud_greedy import candidates
except ImportError:
    from cloud_greedy import candidates
from explab import VelocityCommand


class GraphExplorer:
    def __init__(self):
        self.history = []
        self.visits = {}
        self.edges = {}
        self.last = None

    def encode(self, obs):
        p = obs.state.pose.position_m
        s = obs.scan
        if not np.isfinite(s.ranges_m).all() or not np.isfinite(p).all():
            raise ValueError("nonfinite")
        key = tuple(np.rint(p * 4).astype(int))
        self.history.append(key)
        self.visits[key] = self.visits.get(key, 0) + 1
        if self.last is not None:
            self.edges[self.last, key] = (
                np.linalg.norm(np.subtract(key, self.last)) * 0.25
            )
        self.last = key
        rays, dist = candidates(s)
        valid = (dist > 1.1) & s.valid.all()
        nodes = np.rint((p + 0.5 * rays) * 4).astype(int)
        for q, ok in zip(nodes, valid):
            if ok:
                self.edges[key, tuple(q)] = np.linalg.norm(q - key) * 0.25
        visits = np.array([self.visits.get(tuple(q), 0) for q in nodes])
        self.rays, self.valid = rays, valid
        self.f = s.directions[76]
        x = np.column_stack(
            (
                0.5 * rays,
                dist / 3,
                np.minimum(visits / 10, 1),
                visits == 0,
                np.linalg.norm(nodes - key, axis=1) / 4,
                valid,
            )
        ).astype("f")
        x[~valid] = 0
        return x

    def decode(self, i):
        if i == 18 or not self.valid[i]:
            return VelocityCommand(np.zeros(3, "f"), 1.6)
        d = self.rays[i]
        return VelocityCommand(
            0.55 * d, float(2 * (self.f[0] * d[1] - self.f[1] * d[0]))
        )


def trace(data, infer):
    from explab.replay import replay

    output = []

    class Recorder(GraphExplorer):
        def __call__(self, obs):
            x = self.encode(obs)
            logits = infer(x)
            if not np.isfinite(logits).all():
                raise ValueError("bad logits")
            i = int(logits.argmax())
            cmd = self.decode(i)
            output.append([*x.flatten().tolist(), *logits.tolist(), i, len(self.edges)])
            return cmd

    commands = replay(data, Recorder)
    return np.column_stack((output, commands))


def numpy_actor(weights):
    def linear(name, x):
        return x @ weights[name + ".weight"].T + weights[name + ".bias"]

    def infer(x):
        mask = x[:, 7:]
        node = np.maximum(linear("features_extractor.node", x), 0)
        features = np.r_[x.flatten(), (node * mask).sum(0) / max(mask.sum(), 1.0)]
        hidden = np.tanh(linear("mlp_extractor.policy_net.0", features))
        return linear("action_net", hidden)

    return infer
