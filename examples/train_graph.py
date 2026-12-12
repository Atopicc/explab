import argparse
import json
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.logger import configure
from stable_baselines3.common.vec_env import SubprocVecEnv, VecCheckNan

from .learning import GPUVec, Pool, Task


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--backend", choices=["cpu", "gpu"], default="cpu")
    p.add_argument("--num-envs", type=int, default=8)
    p.add_argument("--steps", type=int, default=20000)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True)
    torch.set_num_threads(1)
    env = (
        GPUVec(a.num_envs)
        if a.backend == "gpu"
        else SubprocVecEnv([Task] * a.num_envs, start_method="fork")
    )
    env = VecCheckNan(env, raise_exception=True)
    model = PPO(
        "MlpPolicy",
        env,
        n_steps=125,
        batch_size=125,
        n_epochs=3,
        seed=a.seed,
        device="cpu",
        policy_kwargs={"features_extractor_class": Pool, "net_arch": [32]},
    )
    model.set_logger(configure(str(a.out), ["csv", "stdout"]))
    model.learn(a.steps)
    x = env.reset()
    model.save(a.out / "model")
    copy = PPO.load(a.out / "model.zip", device="cpu")
    assert np.array_equal(
        model.predict(x, deterministic=True)[0], copy.predict(x, deterministic=True)[0]
    )
    np.savez(
        a.out / "actor.npz",
        **{
            k: v.detach().numpy()
            for k, v in model.policy.state_dict().items()
            if k.startswith(
                ("features_extractor.", "mlp_extractor.policy_net", "action_net")
            )
        },
    )
    (a.out / "schema.json").write_text(
        json.dumps(
            dict(
                schema=1,
                shape=[18, 8],
                actions=19,
                scan=18,
                training_seeds=">=1000",
                transitions=model.num_timesteps,
                **vars(a),
            ),
            default=str,
        )
    )
    env.close()


if __name__ == "__main__":
    main()
