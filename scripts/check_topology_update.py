"""Compare one CPU update to the pinned upstream driver on identical transitions."""

import argparse
import os
import tempfile
import textwrap
from pathlib import Path

import torch

from algorithms.topology_sac import Learner
from examples.topology import configure, seed
from scripts.topology_sources import SOURCES, stage


def upstream_update(reference, buffer, p):
    # Run only the minibatch block, excluding the infinite Ray scheduling loop.
    lines = Path("driver.py").read_text().splitlines()
    (start,) = [i for i, line in enumerate(lines) if "torch.stack(rollouts[0])" in line]
    (end,) = [
        i for i, line in enumerate(lines) if "target_q_update_counter += 1" in line
    ]
    block = textwrap.dedent("\n".join(lines[start:end]))
    scope = {
        **vars(p),
        "torch": torch,
        "nn": torch.nn,
        "rollouts": buffer,
        "device": "cpu",
        "local_device": "cpu",
        "dp_policy": reference.actor,
        "global_policy_net": reference.actor,
        "global_policy_optimizer": reference.optimizers[0],
        "log_alpha": reference.log_alpha,
        "log_alpha_optimizer": reference.optimizers[3],
        "entropy_target": reference.target_entropy,
    }
    for i, net in enumerate(reference.critics, 1):
        scope[f"dp_q_net{i}"] = scope[f"global_q_net{i}"] = net
        scope[f"dp_target_q_net{i}"] = reference.targets[i - 1]
        scope[f"global_q_net{i}_optimizer"] = reference.optimizers[i]
    exec(compile(block, "driver.py", "exec"), scope)  # noqa: S102 - staged from pinned Git object


def compare(method, out):
    src, _ = stage(method, out)
    p, model, worker = configure(method, src, 3)
    seed(0)
    local = Learner(method, model, p, "cpu")
    reference = Learner(method, model, p, "cpu")
    reference.load_state_dict(local.state_dict())
    with torch.no_grad():
        if method == "ir2":
            episode = worker(0, 4, local.actor, None, 0, device="cpu")
            if not episode.run_episode(0):
                raise RuntimeError("IR2 failed to construct graph")
        else:
            episode = worker(0, local.actor, 0)
            episode.run_episode()
    buffer = [c[:2] for c in episode.episode_buffer]
    initial = {k: v.clone() for k, v in local.actor.state_dict().items()}
    local.update([torch.stack(c) for c in buffer])
    upstream_update(reference, buffer, p)
    if all(torch.equal(initial[k], v) for k, v in local.actor.state_dict().items()):
        raise RuntimeError("Actor parameters unchanged")
    torch.testing.assert_close(
        local.state_dict(), reference.state_dict(), rtol=0, atol=1e-7
    )
    print(method, "actor, critics and temperature match after one update")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=SOURCES)
    args = parser.parse_args()
    root = Path.cwd()
    with tempfile.TemporaryDirectory() as tmp:
        try:
            compare(args.method, Path(tmp))
        finally:
            os.chdir(root)
