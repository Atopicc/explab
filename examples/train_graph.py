import argparse
import json
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.logger import configure
from stable_baselines3.common.vec_env import SubprocVecEnv, VecCheckNan, VecMonitor

from .learning import GPUVec, MaskedPolicy, Pool, Task


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--backend", choices=["cpu", "gpu"], default="cpu")
    p.add_argument("--num-envs", type=int, default=8)
    p.add_argument("--steps", type=int, default=20000)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--macro", type=int, choices=[1, 2, 3, 4], default=2)
    p.add_argument("--masked", action="store_true")
    a = p.parse_args()
    if a.num_envs < 1 or a.steps < 1:
        p.error("positive steps and num-envs required")
    a.out.mkdir(parents=True)
    torch.set_num_threads(1)
    env = (
        GPUVec(a.num_envs, a.macro)
        if a.backend == "gpu"
        else SubprocVecEnv(
            [lambda: Task(macro=a.macro)] * a.num_envs, start_method="fork"
        )
    )
    env = VecMonitor(
        env,
        str(a.out / "episodes.monitor.csv"),
        info_keywords=(
            "seed",
            "episode_seed",
            "coverage",
            "invalid_rate",
            "collision",
            "distance",
            "ticks",
        ),
    )
    env = VecCheckNan(env, raise_exception=True)
    model = PPO(
        MaskedPolicy if a.masked else "MlpPolicy",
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
    import csv

    with (a.out / "progress.csv").open() as f:
        for row in csv.DictReader(f):
            if not all(np.isfinite(float(value)) for value in row.values() if value):
                raise ValueError("nonfinite training log")
    if not all(torch.isfinite(v).all() for v in model.policy.parameters()):
        raise ValueError("nonfinite parameters")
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
                schema=2 if a.masked else 1,
                shape=[18, 8],
                actions=19,
                scan=18,
                training_seeds=">=1000",
                world="two_rooms",
                geometry_seed=1234 if a.backend == "gpu" else "per episode",
                rollout=125,
                batch_size=125,
                epochs=3,
                dt=0.2,
                episode_limit=300,
                feature_names=[
                    "dx",
                    "dy",
                    "dz",
                    "clearance",
                    "visits",
                    "novel",
                    "length",
                    "valid",
                ],
                transitions=model.num_timesteps,
                **vars(a),
            ),
            default=str,
        )
    )
    env.close()


if __name__ == "__main__":
    main()
