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
    def __init__(self, shared=False, macro=1):
        if macro not in (1, 2, 3, 4):
            raise ValueError("macro must be 1–4 ticks")
        self.macro = macro
        self.shared = shared
        self.action_space = gym.spaces.Discrete(19)
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (18, 8), np.float32)
        self.pending = None

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None or not hasattr(self, "sequence"):
            self.sequence = np.random.SeedSequence(seed)
        self.episode_seed = int(self.sequence.spawn(1)[0].generate_state(1)[0])
        self.pending = None
        self.decisions = 0
        self.seed_id = (
            int(np.random.default_rng(self.episode_seed).integers(1000, 2**31))
            if not self.shared
            else 1234
        )
        self.sim = Sim(World("two_rooms", self.seed_id))
        self.ev = Evaluator(self.sim)
        self.graph = GraphExplorer()
        obs = self.sim.observe()
        self.coverage = self.ev.update(obs.scan)
        self.invalid = 0
        return self.graph.encode(obs), {}

    def step(self, i):
        if not self.action_space.contains(i):
            raise ValueError("invalid index")
        self.decisions += 1
        origin = self.sim.distance
        total = 0.0
        cmd = self.graph.decode(i)
        self.invalid += int(i != 18 and not self.graph.valid[i])
        for tick in range(self.macro):
            frame = None if self.pending is None else self.pending[tick]
            x, reward = self.advance(cmd, frame)
            total += reward
            if self.sim.collision or self.sim.tick >= 300:
                break
        self.pending = None
        s = self.sim
        return (
            x,
            float(total),
            s.collision,
            s.tick >= 300 or self.decisions >= 300,
            {
                "coverage": self.coverage,
                "invalid_rate": self.invalid / self.decisions,
                "seed": self.seed_id,
                "episode_seed": self.episode_seed,
                "ticks": s.tick,
                "collision": s.collision,
                "distance": s.distance,
                "travel": s.distance - origin,
            },
        )

    def advance(self, cmd, frame):
        s = self.sim
        before = s.distance
        if frame is None:
            s.step(cmd.linear_enu_mps, cmd.yaw_rate_radps)
            obs = s.observe()
        else:
            p, h, r, c, d, yaw = frame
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
        return self.graph.encode(obs), float(reward)


from stable_baselines3.common.vec_env import DummyVecEnv


class GPUVec(DummyVecEnv):
    def __init__(self, n, macro=1):
        from explab_framework.gpu import Batch

        super().__init__([lambda: Task(True, macro)] * n)
        self.batch = Batch(World("two_rooms", 1234), n)

    def step_wait(self):
        cmds = [env.graph.decode(i) for env, i in zip(self.envs, self.actions)]
        yaw = np.array([env.sim.yaw for env in self.envs])
        for env in self.envs:
            env.pending = []
        for step in range(self.envs[0].macro):
            yaw = yaw + 0.2 * np.array([c.yaw_rate_radps for c in cmds])
            dirs = np.stack([beams(y) for y in yaw])
            results = self.batch.step(
                [c.linear_enu_mps for c in cmds],
                [step == 0 and e.sim.tick == 0 for e in self.envs],
                dirs,
            )
            for env, data in zip(self.envs, zip(*results, dirs, yaw)):
                env.pending.append(data)
        return super().step_wait()


from stable_baselines3.common.policies import ActorCriticPolicy


class MaskedPolicy(ActorCriticPolicy):
    """Use the identical observed node mask for sampling, prediction and PPO updates."""

    def distribution_and_value(self, obs):
        actor, critic = self.mlp_extractor(self.extract_features(obs))
        scores = self.action_net(actor)
        valid = torch.cat(
            (obs[:, :, 7] > 0, torch.ones_like(scores[:, -1:], dtype=torch.bool)), dim=1
        )
        logits = scores.masked_fill(~valid, -1e8)
        return self.action_dist.proba_distribution(
            action_logits=logits
        ), self.value_net(critic)

    def get_distribution(self, obs):
        return self.distribution_and_value(obs)[0]

    def forward(self, obs, deterministic=False):
        distribution, value = self.distribution_and_value(obs)
        actions = distribution.get_actions(deterministic=deterministic)
        return actions, value, distribution.log_prob(actions)

    def evaluate_actions(self, obs, actions):
        distribution, value = self.distribution_and_value(obs)
        return value, distribution.log_prob(actions), distribution.entropy()
