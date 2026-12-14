"""Train or evaluate upstream graph policies in isolated 2D exploration simulators."""

import argparse
import importlib
import io
import json
import multiprocessing
import os
import random
import shutil
import sys
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from pathlib import Path

import numpy as np
import torch

from algorithms.topology_sac import Learner, policy
from scripts.topology_sources import SOURCES, stage


def configure(method, source, steps):
    os.environ["MPLBACKEND"] = "Agg"
    torch.set_num_threads(1)
    os.chdir(source)
    sys.path.insert(0, str(source))
    import parameter as p

    p.MAX_EPISODE_STEP = steps
    p.LOAD_MODEL = False
    p.USE_GPU_GLOBAL = False
    if method == "ir2":
        p.NODE_INPUT_DIM = p.INPUT_DIM
        p.MAX_EPS_STEPS = steps
        import model
        from multi_robot_worker import Worker
    elif method == "marvel":
        from utils import model
        from utils.multi_agent_worker import MultiAgentWorker as Worker
    else:
        model = importlib.import_module("model")
        from worker import Worker
    return p, model, Worker


def seed(value):
    np.random.seed(value % (2**32))
    random.seed(value)
    torch.manual_seed(value)


def init_worker(method, source, steps):
    global actor, worker_type, params
    p, model, worker_type = configure(method, source, steps)
    params = p
    actor = policy(model, p).eval()


@torch.no_grad()
def rollout(weights, episode, seed_value, training):
    seed(seed_value)
    actor.load_state_dict(weights)
    start = time.monotonic()
    ir2 = hasattr(params, "NUM_ROBOTS_MIN")
    if ir2:
        count = int(np.random.randint(params.NUM_ROBOTS_MIN, params.NUM_ROBOTS_MAX + 1))
        worker = worker_type(0, count, actor, None, episode, device="cpu")
        messages = io.StringIO()
        with redirect_stdout(messages):
            valid = worker.run_episode(episode)
        if not valid:
            return {
                "episode": episode,
                "seed": seed_value,
                "stop": "graph_failure",
                "diagnostic": messages.getvalue().strip()[-1024:]
                or "Worker returned False",
                "seconds_before_failure": time.monotonic() - start,
                "agents": count,
            }, []
    else:
        worker = worker_type(0, actor, episode)
        worker.run_episode()
    metrics = worker.perf_metrics
    buffer = worker.episode_buffer
    stats = {
        "episode": episode,
        "seed": seed_value,
        "seconds": time.monotonic() - start,
        "distance_m": float(metrics["travel_dist"]),
        "free_fraction": float(metrics["explored_rate"]),
        "stop": "utility_exhausted" if metrics["success_rate"] else "step_limit",
        "steps": len(buffer[0]) // len(getattr(worker, "robot_list", [None])),
    }
    stats["agents"] = len(getattr(worker, "robot_list", [None]))
    if ir2:
        stats["distance_cells"] = stats.pop("distance_m")
        stats["connectivity_rate"] = float(metrics["connectivity_rate"])
        if metrics["success_rate"]:
            stats["stop"] = "team_99_percent"
    # NumPy transport avoids a shared-memory file descriptor per transition.
    data = []
    if training:
        for index, column in enumerate(buffer):
            # IR2's binary adjacency matrices use float32 in the network.
            # Store them as bool in transit and replay to bound host RAM.
            if ir2 and index in (5, 14):
                column = [t.bool() for t in column]
            data.append(torch.stack(column).numpy())
    return stats, data


def save(path, learner, meta):
    tmp = path.with_suffix(".tmp")
    torch.save(
        dict(
            **meta,
            network=learner.state_dict(),
            optimizers=[o.state_dict() for o in learner.optimizers],
        ),
        tmp,
    )
    tmp.replace(path)


def positive(s):
    n = int(s)
    if n < 1:
        raise argparse.ArgumentTypeError("Expected a positive integer")
    return n


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["train", "eval"])
    parser.add_argument("method", choices=SOURCES)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cpu")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--episodes", type=positive, default=1)
    parser.add_argument("--workers", type=positive, default=1)
    parser.add_argument("--steps", type=positive)
    parser.add_argument("--difficulty", choices=["easy", "difficult"], default="easy")
    parser.add_argument("--batch", type=positive)
    parser.add_argument("--warmup", type=positive)
    parser.add_argument("--save-every", type=positive, default=32)
    parser.add_argument("--map-offset", type=int, default=0)
    parser.add_argument("--map-count", type=positive)
    a = parser.parse_args()
    training = a.mode == "train"
    if not training and not a.checkpoint:
        parser.error("Evaluation requires --checkpoint")
    if a.device == "cuda" and not torch.cuda.is_available():
        parser.error("CUDA unavailable in this PyTorch installation")
    if a.device == "cuda":
        compiler = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
        if not compiler:
            compiler = str(Path(".deps/ros2plan/bin/gcc").resolve())
        path = shutil.which(compiler)
        if not path:
            parser.error(
                "CUDA training requires gcc or clang. Set CC to the compiler path."
            )
        os.environ["CC"] = str(Path(path).absolute())
    if a.difficulty != "easy" and a.method != "ir2":
        parser.error("Difficulty is specific to IR2")
    if not a.steps:
        a.steps = (196 if a.difficulty == "easy" else 384) if a.method == "ir2" else 128
    out = a.out.resolve()
    checkpoint = a.checkpoint.resolve() if a.checkpoint else None
    out.mkdir(parents=True)
    source, maps = stage(a.method, out, a.difficulty)
    if not 0 <= a.map_offset < len(maps):
        parser.error("Map offset outside the map set")
    a.map_count = a.map_count or len(maps) - a.map_offset
    if a.map_offset + a.map_count > len(maps):
        parser.error("Selected range exceeds the map set")
    p, model, _ = configure(a.method, source, a.steps)
    batch = a.batch or p.BATCH_SIZE
    warmup = max(batch, a.warmup or p.MINIMUM_BUFFER_SIZE)
    if warmup > p.REPLAY_SIZE:
        parser.error("Batch or warmup exceeds replay capacity")
    revision = SOURCES[a.method][1]
    seed(a.seed)
    learner = Learner(a.method, model, p, a.device)
    start = updates = 0
    if checkpoint:
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)
        if (state["method"], state["revision"]) != (a.method, revision):
            raise ValueError("Checkpoint method or revision mismatch")
        learner.load_state_dict(state["network"])
        transfer = state.get("difficulty", "easy") != a.difficulty
        if transfer:
            if not training or a.difficulty != "difficult":
                raise ValueError(
                    "Only IR2 easy to difficult training transfer is supported"
                )
            with torch.no_grad():
                learner.log_alpha.fill_(p.INITIAL_LOG_ALPHA)
        elif training:
            start, updates = state["episode"], state["updates"]
            for optimizer, saved in zip(
                learner.optimizers, state["optimizers"], strict=True
            ):
                optimizer.load_state_dict(saved)
    config = dict(
        vars(a),
        revision=revision,
        torch=torch.__version__,
        batch=batch,
        warmup=warmup,
        agents=[p.NUM_ROBOTS_MIN, p.NUM_ROBOTS_MAX]
        if a.method == "ir2"
        else getattr(p, "N_AGENTS", 1),
        capacity=p.REPLAY_SIZE,
        lr=p.LR,
        gamma=p.GAMMA,
    )
    (out / "config.json").write_text(json.dumps(config, default=str, indent=2))
    initial_updates = updates
    records = []
    replay = deque(maxlen=p.REPLAY_SIZE)
    rng = random.Random(a.seed + start)
    group = 4 if a.method == "marvel" else 8
    end = start + a.episodes
    with (
        ProcessPoolExecutor(
            max_workers=min(a.workers, a.episodes),
            mp_context=multiprocessing.get_context("spawn"),
            initializer=init_worker,
            initargs=(a.method, source, a.steps),
        ) as pool,
        (out / "episodes.jsonl").open("w") as log,
    ):
        for first in range(start + 1, end + 1, a.workers):
            weights = {
                k: v.detach().cpu().clone()
                for k, v in learner.actor.state_dict().items()
            }
            jobs = {}
            for i in range(first, min(first + a.workers, end + 1)):
                index = a.map_offset + (i - 1) % a.map_count
                jobs[i] = pool.submit(rollout, weights, index, a.seed + i, training)
            for i, job in jobs.items():
                stats, data = job.result()
                stats["map"] = maps[stats["episode"]]
                stats["episode"] = i
                if training:
                    replay.extend(zip(*data, strict=True))
                    if data and len(replay) >= warmup:
                        for _ in range(group):
                            samples = rng.sample(list(replay), batch)
                            tensors = [
                                torch.from_numpy(np.stack(c)).to(a.device)
                                for c in zip(*samples, strict=True)
                            ]
                            if a.method == "ir2":
                                for idx in (5, 14):
                                    tensors[idx] = tensors[idx].float()
                            stats.update(learner.update(tensors))
                            updates += 1
                        if updates % 64 == 0:
                            learner.targets.load_state_dict(
                                learner.critics.state_dict()
                            )
                    if i % a.save_every == 0 or i == end:
                        save(
                            out / "checkpoint.pt",
                            learner,
                            {
                                "method": a.method,
                                "difficulty": a.difficulty,
                                "revision": revision,
                                "episode": i,
                                "updates": updates,
                            },
                        )
                stats["updates"] = updates
                records.append(stats)
                line = json.dumps(stats, allow_nan=False)
                print(line, flush=True)
                print(line, file=log, flush=True)
    summary = {
        "method": a.method,
        "mode": a.mode,
        "episodes": a.episodes,
        "updates": updates,
        "new_updates": updates - initial_updates,
        "graph_failures": sum(r["stop"] == "graph_failure" for r in records),
        "completed": sum(
            r["stop"] in ("team_99_percent", "utility_exhausted") for r in records
        ),
    }
    for key in (
        "free_fraction",
        "seconds",
        "distance_m",
        "distance_cells",
        "connectivity_rate",
    ):
        values = [r[key] for r in records if key in r]
        if values:
            summary["mean_" + key] = sum(values) / len(values)
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False))
    if summary["graph_failures"] == a.episodes:
        raise SystemExit("No valid rollouts. Check episodes.jsonl.")
    if training and updates == initial_updates:
        print("Replay warmup only. No optimization yet.", file=sys.stderr)


if __name__ == "__main__":
    main()
