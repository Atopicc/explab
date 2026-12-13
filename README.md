# EXPLAB

Research framework for simulated 3D exploration. Run all commands from this directory. The environments on this machine are already installed. For a new machine see [environment](docs/environment.md). See [results and limitations](PROGRESS.md) and [interfaces](docs/interfaces.md).

[Framework verification report](docs/framework.md) · [Experiment chart](runs/framework/overview.png) · [Research integrations](integrations/README.md)

[Exploration papers and benchmark guide](docs/exploration-papers.md) · [Research results](integrations/research-results.md)

Run the matched CPU planner comparison with `.cpu/bin/python -m examples.frontier_suite --out runs/new-comparison`. See [research setup](integrations/README.md) for TARE, FALCON, FAEP and ARiADNE.

## PX4 and Gazebo exploration

The office runner uses **ROS 2 Jazzy** by default for TARE, FUEL, FAEP, FALCON and EPIC. Build the C++ nodes with `scripts/build_ros2.sh`. See the [port and replay checks](docs/ros2-planners.md) and [whole-office comparison](docs/office-missions.md).

Run the [five upstream planners in Willow Garage](docs/office-sitl.md) with `scripts/check_native_sitl.sh runs/new-office`. Use `.cpu/bin/python -m examples.run_sitl --agent FALCON --world office --steps 100 --out runs/new-falcon` for one flight.

See the [closed-loop SITL guide and results](docs/sitl.md). Run one local simulation with `.cpu/bin/python -m examples.run_sitl --agent Frontier --world two_rooms --steps 50 --out runs/new-flight`. Run the full suite with `scripts/check_exploration_sitl.sh runs/new-sitl-suite`. Use a fresh output directory for each invocation.

## CPU quick start

Use a fresh output path each time. Existing results are preserved.

```bash
source .cpu/bin/activate
python -m pytest -m 'not gpu and not ros and not sitl'
python -m examples.run_cloud --world two_rooms --seed 42 --steps 300 --out runs/new-cloud
python -m examples.run_frontier --world two_rooms --seed 42 --steps 300 --out runs/new-frontier
python -m examples.benchmark --world two_rooms --seeds 0 1 2 --out runs/new-bench
python -m examples.custom_agent --out runs/new-custom --steps 20
python -m examples.export_sdf runs/new-cloud/manifest.json runs/new-room.sdf
```

World choices are empty, two_rooms and shelves. See examples/custom_agent.py for a scan-only policy. The baseline runners write a manifest, CSV, JSON summary, trajectory and coverage plot. Timeout retains the last observation. The denominator is a discrete reachable free set. The small scenes can saturate quickly.

## Learning and CUDA geometry

```bash
.rl/bin/python -m examples.toy
.rl/bin/python -m examples.train_graph --backend cpu --num-envs 8 --steps 20000 --seed 1 --out runs/new-train
.rl/bin/python -m examples.eval_graph --checkpoint runs/new-train/model.zip --world two_rooms --seeds 100 101 102 --out runs/new-eval
.gpu/bin/python -m pytest -m gpu -rs
.gpu/bin/python -m examples.profile_sim --backend gpu --num-envs 1 8 32 128 --warmup 50 --steps 200 --out runs/new-profile
.rl/bin/python -m examples.train_graph --backend gpu --num-envs 32 --steps 20000 --seed 1 --out runs/new-gpu
```

PPO uses CPU PyTorch in both configurations. CUDA handles simulation geometry. Training rounds up to complete rollouts of 125 steps per environment. Only load trusted checkpoints. The two training configurations differ in scene distribution and batch size.

## Framework checks

The commands below use the existing local environments. Each writes to a fresh output directory.

```bash
scripts/check_cpu.sh
scripts/check_gpu.sh
.rl/bin/python -m pytest -m rl -q
.cpu/bin/python -m pytest -m ros -q
scripts/check_sitl.sh runs/my-sitl runs/framework/rooms.sdf
.cpu/bin/python -m examples.sitl_replay runs/my-sitl/bag runs/my-sitl/replay
```

The check_sitl.sh script is an unarmed telemetry test. The camera controller experiment uses Gazebo depth and the kinematic motion model. For the recorded builds and experiments see [Framework reproduction](docs/framework.md).

## Earlier Runtime checks

```bash
bash scripts/check_parity.sh release/cloud/new
bash scripts/check_graph.sh runs/new-train release/graph/new
.rt/bin/python -I -m explab_runtime.run_graph release/graph/new
```

These checks are separate from Framework verification. Use only locally built or independently reviewed bundles. The checks install the selected wheels into .rt. Checksums detect file changes but do not authenticate a release. Select a fresh directory to rebuild after changing source or weights. To restore a previous bundle reinstall its wheels. No live flight interface is connected.

The recorded run folders and releases are local and gitignored. Run .cpu/bin/python -m examples.results to rebuild runs/results.png from the recorded folders.
