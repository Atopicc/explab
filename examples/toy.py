"""One-step branch task. Require at least 90% over the two equiprobable signs."""

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3 import PPO


class Branch(gym.Env):
    observation_space = gym.spaces.Box(-1, 1, (1,), np.float32)
    action_space = gym.spaces.Discrete(2)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.sign = int(self.np_random.integers(2))
        return np.array([2 * self.sign - 1], dtype="f"), {}

    def step(self, i):
        return np.zeros(1, "f"), float(1 if i == self.sign else -1), True, False, {}


if __name__ == "__main__":
    torch.set_num_threads(1)
    model = PPO(
        "MlpPolicy", Branch(), seed=7, n_steps=64, n_epochs=5, learning_rate=0.003
    )
    model.learn(1024)
    score = np.mean(
        model.predict(np.array([[-1], [1]], dtype="f"), deterministic=True)[0]
        == np.arange(2)
    )
    print("random expectation 0.5, trained", score)
    assert score >= 0.9
