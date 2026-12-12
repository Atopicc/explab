"""Local scan-only controller with visit memory."""

import numpy as np
from explab import VelocityCommand


def candidates(s):
    d = s.directions
    ids = np.arange(153).reshape(9, 17)[2:7:2, 3:14:2].flatten()
    rays = d[ids]
    cone = rays @ d.T > 0.88
    clear = np.min(np.where(cone, np.where(s.valid, s.ranges_m, 0), np.inf), axis=1)
    return rays, clear


class Cloud:
    def __init__(self):
        self.history = []
        self.recent = []

    def __call__(self, obs):
        p = obs.state.pose.position_m
        self.history.append(p.copy())
        rays, clear = candidates(obs.scan)
        novel = np.linalg.norm(p + 1.1 * rays[:, None] - self.history, axis=2).min(1)
        score = (
            novel
            + 0.35 * clear
            - 0.25 * np.abs(rays[:, 2])
            + 0.12 * (rays @ obs.scan.directions[76])
        )
        i = score.argmax()
        self.recent = (self.recent + [obs.scan.points()])[-10:]
        points = np.concatenate(self.recent)
        close = np.any(np.max(np.abs(points - (p + 0.2 * rays[i])), axis=1) < 0.43)
        if (
            close
            or clear[i] < 1.05
            or np.min(obs.scan.ranges_m) < 0.73
            or not obs.scan.valid.all()
        ):
            return VelocityCommand(np.zeros(3, "f"), 1.8)
        d = rays[i]
        f = obs.scan.directions[76]
        turn = 2 * (f[0] * d[1] - f[1] * d[0])
        return VelocityCommand(0.55 * d, float(turn))
