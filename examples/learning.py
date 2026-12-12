import gymnasium as gym
import numpy as np
import torch
from explab import Observation, Pose, RangeScan, RobotState
from explab_framework.metrics import Evaluator
from explab_framework.sim import Sim, World, beams
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor
from torch import nn

from algorithms.graph import GraphExplorer


class Pool(BaseFeaturesExtractor):
    def __init__(self, observation_space):
        super().__init__(observation_space, 160)
        self.node = nn.Linear(8, 16)

    def forward(self, x):
        mask = x[:, :, 7:]
        pooled = (torch.relu(self.node(x)) * mask).sum(1) / mask.sum(1).clamp(min=1)
        return torch.cat((x.flatten(1), pooled), 1)


class Task(gym.Env):
    def __init__(self, shared=False):
        self.shared = shared
        self.action_space = gym.spaces.Discrete(19)
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (18, 8), np.float32)
        self.pending = None

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.seed_id = (
            int(self.np_random.integers(1000, 2**31)) if not self.shared else 1234
        )
        self.sim = Sim(World("two_rooms", self.seed_id))
        self.ev = Evaluator(self.sim)
        self.graph = GraphExplorer()
        obs = self.sim.observe()
        self.coverage = self.ev.update(obs.scan)
        self.invalid = 0
        return self.graph.encode(obs), {}

    def step(self, i):
        s = self.sim
        before = s.distance
        self.invalid += int(i != 18 and not self.graph.valid[i])
        if self.pending is None:
            cmd = self.graph.decode(i)
            s.step(cmd.linear_enu_mps, cmd.yaw_rate_radps)
            obs = s.observe()
        else:
            p, h, r, c, d, yaw = self.pending
            self.pending = None
            s.distance += np.linalg.norm(p - s.p)
            s.p = p.astype(float)
            s.tick += 1
            s.collision = bool(c)
            s.yaw = yaw
            stamp = s.tick * 200000000
            scan = RangeScan(
                np.broadcast_to(p, d.shape), d, r, h, np.ones_like(h), stamp, 3.0
            )
            obs = Observation(
                RobotState(
                    Pose(s.p, np.array([0, 0, np.sin(yaw / 2), np.cos(yaw / 2)]), stamp)
                ),
                scan,
            )
        f = self.ev.update(obs.scan)
        reward = f - self.coverage - 0.01 * (s.distance - before) - s.collision
        self.coverage = f
        return (
            self.graph.encode(obs),
            float(reward),
            s.collision,
            s.tick >= 300,
            {
                "coverage": f,
                "invalid_rate": self.invalid / s.tick,
                "seed": self.seed_id,
            },
        )


from stable_baselines3.common.vec_env import DummyVecEnv


class GPUVec(DummyVecEnv):
    def __init__(self, n):
        from explab_framework.gpu import Batch

        super().__init__([lambda: Task(True)] * n)
        self.batch = Batch(World("two_rooms", 1234), n)

    def step_wait(self):
        cmds = [env.graph.decode(i) for env, i in zip(self.envs, self.actions)]
        yaw = [env.sim.yaw + 0.2 * c.yaw_rate_radps for env, c in zip(self.envs, cmds)]
        dirs = np.stack([beams(y) for y in yaw])
        results = self.batch.step(
            [c.linear_enu_mps for c in cmds], [e.sim.tick == 0 for e in self.envs], dirs
        )
        for env, data in zip(self.envs, zip(*results, dirs, yaw)):
            env.pending = data
        return super().step_wait()
