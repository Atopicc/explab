# EXPLAB verification record

## ROS 2 office planners

The default [Jazzy planner stack](docs/ros2-planners.md) runs TARE, FUEL, FAEP, FALCON and EPIC with PX4 Gazebo SITL. [Long missions](docs/office-missions.md) include measured paths, elapsed simulation time, coverage, equal-time comparisons and stop reasons. None reached full coverage. The older records below describe earlier revisions.

## Exploration paper integrations

See the [literature review](docs/exploration-papers.md) and [experiment record](integrations/research-results.md) for the newer TARE, FAEP, FALCON and ARiADNE runs and three local classical baselines. The Runtime and Shared trees were unchanged.

## Earlier Framework status

See the [Framework verification report](docs/framework.md) for CPU and CUDA benchmarks, PPO, Gazebo, disarmed PX4 telemetry and the FUEL and EPIC runs. All 22 tests passed across the prepared environments. Runtime and real flight are outside this update.

## Historical record before the Framework update

The following entries describe the earlier checkout. The new report supersedes its Framework blockers and results.

Core source revision 8d621a2. Commands below ran from the checkout root. The outputs are local under runs and release. Initial GPU visibility required host execution. The system Python venv attempt failed with exit 1. The bundled interpreter worked. PyPI name resolution initially failed inside the sandbox. Host downloads completed.

## P0 — PASS for local CPU and isolated Runtime

scripts/preflight.sh exited 0. See runs/host.txt for host hardware and runs/preflight.txt for the restricted process. The original setup run installed ./shared[test] and ./framework[test] editable into .cpu and ./shared and ./runtime[test] into .rt. Both imports and the Runtime exclusions passed, exit 0. See runs/install.log, gpu-install.log, runs/rl-install.log and docs/*.lock. The isolated Runtime was subsequently switched to release wheels.

## P1 — CPU benchmark and cloud replay PASS, wider validation IN_PROGRESS

| Command | Exit | Evidence |
|---|---|---|
| .cpu/bin/python -m pytest -q -m 'not gpu and not ros and not sitl' | 0 | runs/cpu-test.log, 8 passed, RL skipped |
| .cpu/bin/python -m examples.benchmark --out runs/verified | 0 | runs/verified/episodes.csv and summary.png |
| .cpu/bin/python -m examples.custom_agent --steps 20 --out runs/custom | 0 | runs/custom/summary.json |
| bash scripts/check_parity.sh release/cloud/verified | 0 | runs/verified-cloud.log, 128 matches, negative checks |
| .cpu/bin/python -m examples.export_sdf runs/cloud-safe42/manifest.json runs/two_rooms.sdf | 0 | runs/two_rooms.sdf |

Seed 42 cloud and frontier runs are in runs/cloud-safe42 and runs/frontier42. Final coverage rose from 24.1% to 92.9% and 100% respectively. Both reached the 300-tick limit. The first analytic test used a wrong distance and was corrected for the ray origin. Early reports failed from a duplicate key. Incomplete outputs remain in runs/incomplete-*. Earlier cloud collisions in runs/cloud42 and runs/p1-bench motivated a recent-hit clearance check. The final runs/verified set completed 6 of 6 episodes without collisions, mean cloud coverage 92.54% and frontier 100%. The three scene seeds vary doorway width only. They were used during development.

Remaining limitations include box-only CPU geometry, incomplete arbitrary sensor extrinsics and limited testing of noisy scans and degenerate grid cases. Runtime checks cover replay, not unattended control.

## P2 — IN_PROGRESS

All commands in this table exited 0. Model reload checks were part of training. See runs/results.png for curves and comparison.

| Invocation | Evidence |
|---|---|
| .rl/bin/python -m pytest -q -m 'not gpu' | runs/rl-test.log, 9 passed |
| .rl/bin/python -m examples.toy | runs/toy.log, score 1.0 vs 0.5 random expectation |
| .rl/bin/python -m examples.train_graph --out runs/train1 | runs/train.log, 8 CPU workers, 20000 transitions |
| .rl/bin/python -m examples.train_graph --backend gpu --num-envs 32 --steps 20000 --out runs/gpu-train | runs/gpu-train.log, 20000 transitions |
| .rl/bin/python -m examples.eval_graph --checkpoint runs/train1/model.zip --out runs/eval1 | runs/eval1/episodes.csv |
| .rl/bin/python -m examples.eval_graph --checkpoint runs/gpu-train/model.zip --out runs/gpu-eval | runs/gpu-eval/episodes.csv |
| bash scripts/check_graph.sh runs/train1 release/graph/verified-cpu | runs/verified-cpu.log, 128 matches, maximum error 2.98e-8 |
| bash scripts/check_graph.sh runs/gpu-train release/graph/verified-gpu | runs/verified-gpu.log, 128 matches, maximum error 5.96e-8 |
| .gpu/bin/python -m pytest -m gpu -q | runs/gpu-test.log, CUDA comparison passed |
| .gpu/bin/python -m examples.profile_sim --backend gpu --num-envs 1 8 32 128 --warmup 50 --steps 200 --out runs/gpu-profile | runs/gpu-profile/*.json |
| .cpu/bin/python -m examples.profile_sim --backend cpu --num-envs 32 --out runs/cpu-profile | runs/cpu-profile/32.json |

On held-out seeds 100–102 the CPU and CUDA geometry policies averaged 71.62% and 82.92% coverage. Random averaged 96.92%. Greedy averaged 99.94% with one collision. CPU policy invalid selections triggered rotation about 90% of the time. Investigate masking on a new validation set before drawing performance conclusions. These are smoke runs.

At batch 32 the fixed-command profile measured 935 CPU and 977 CUDA transitions/s with graph and evaluator. CUDA geometry alone reached 10.69 million rays/s. The evaluator remained on CPU. Readback time includes synchronization. Warp pool high water excludes driver allocations. Separate transfer timing, total peak VRAM, per-episode training manifests, multi-tick macro actions and comprehensive reset and deployment fault tests remain open. No general speedup or convergence claim.

## P3 — BLOCKED for live integration

ROS 2, Gazebo, colcon and PX4 are missing. Recheck with scripts/preflight.sh, command -v colcon and ls /opt/ros. The offline ENU/NED and FLU/FRD tests and SDF geometry checks passed. No middleware, offboard, time synchronization, safety supervisor, rosbag or SITL acceptance. A compatible installation and actual simulator measurements are still required.

## P4 — DEFERRED

FUEL, EPIC, ARiADNE, A-TARE and Isaac Lab have not been integrated or reproduced. No upstream demo results.

## P5 — BLOCKED

No Jetson or aircraft validation. No device changes, arming or flight. This code is for simulation and offline replay only.
