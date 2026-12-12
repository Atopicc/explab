import argparse
import json
import time
from pathlib import Path

import numpy as np
from explab import Observation, Pose, RangeScan, RobotState
from explab_framework.metrics import Evaluator
from explab_framework.sim import Sim, World

from algorithms.graph import GraphExplorer

clock = time.perf_counter


def profile(backend, n, warmup, steps):
    gpu = backend == "gpu"
    world = World("two_rooms", 42)
    sims = [Sim(world) for _ in range(n)]
    ev = [Evaluator(s) for s in sims]
    graphs = [GraphExplorer() for _ in sims]
    dirs = sims[0].scan().directions
    if gpu:
        import warp as wp
        from explab_framework.gpu import Batch

        batch = Batch(world, n)
    sim = graph = evaluator = copy = upload = 0.0
    peak = 0
    for t in range(-warmup, steps):
        cmd = np.tile([0.35, 0.02, 0], (n, 1))
        reset = (np.arange(n) + t) % 30 == 0
        if t == 0:
            reset[:] = True
        a = clock()
        if gpu:
            pos, hit, ranges, _collision = batch.step(cmd, reset)
            wp.synchronize()
            if t >= 0:
                copy += batch.transfer
                upload += batch.upload
                device = wp.get_device(batch.device)
                peak = max(peak, device.total_memory - device.free_memory)
        else:
            for i in range(n):
                if reset[i]:
                    sims[i] = Sim(world)
                sims[i].step(cmd[i], 0.0)
            scans = [s.scan() for s in sims]
            pos = [s.p for s in sims]
        b = clock()
        obs = []
        for i in range(n):
            if reset[i]:
                graphs[i] = GraphExplorer()
                ev[i].seen.clear()
            p = pos[i].astype(float)
            scan = (
                RangeScan(
                    np.broadcast_to(pos[i], dirs.shape),
                    dirs,
                    ranges[i],
                    hit[i],
                    np.ones(153, bool),
                    0,
                    3.0,
                )
                if gpu
                else scans[i]
            )
            x = Observation(
                RobotState(Pose(p, np.array([0.0, 0.0, 0.0, 1.0]), scan.stamp_ns)), scan
            )
            graphs[i].encode(x)
            obs.append(x)
        c = clock()
        for e, x in zip(ev, obs):
            e.update(x.scan)
        if t >= 0:
            sim += b - a
            graph += c - b
            evaluator += clock() - c
    total = n * steps
    return {
        "backend": backend,
        "batch": n,
        "steps": steps,
        "rays_s": 153 * total / sim,
        "transitions_s": total / (sim + graph + evaluator),
        "without_evaluator_sps": total / (sim + graph),
        "simulation_s": sim,
        "graph_s": graph,
        "evaluator_s": evaluator,
        "readback_s": copy,
        "upload_s": upload,
        "sampled_device_used_peak_bytes": peak if gpu else None,
        "memory_scope": "entire device sampled once per step" if gpu else None,
        "rays_per_step": 153,
        "world": "two_rooms",
        "seed": 42,
        "warmup": warmup,
        "warp_pool_high_bytes": wp.get_mempool_used_mem_high("cuda:0") if gpu else None,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--backend", choices=["cpu", "gpu"], required=True)
    p.add_argument("--num-envs", type=int, nargs="+", default=[1, 8, 32, 128])
    p.add_argument("--warmup", type=int, default=50)
    p.add_argument("--steps", type=int, default=200)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True)
    for n in a.num_envs:
        row = profile(a.backend, n, a.warmup, a.steps)
        print(row, flush=True)
        (a.out / f"{n}.json").write_text(json.dumps(row, indent=2))
