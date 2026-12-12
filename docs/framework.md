# EXPLAB Framework verification

This record covers the simulation and research code. Runtime and Shared were left unchanged. The evidence lives under `runs/framework/` on the prepared host and is excluded from Git.

## Repeating the checks

Follow the [environment instructions](environment.md) on a new host. From the repository root, choose a new output directory and run

```bash
scripts/check_framework.sh runs/repeat
```

This combines the individual CPU, CUDA, learning, Gazebo and unarmed SITL commands used here. The wrapper was syntax checked. The measurements below came from individual invocations. The two ROS 1 research workspaces have separate [FUEL](../integrations/FUEL/README.md) and [EPIC](../integrations/EPIC/README.md) procedures. They can be run independently of ROS 2.

For a shorter test pass on the prepared machine, run

```bash
.cpu/bin/python -m pytest -q -m 'not gpu and not rl and not ros and not sitl'
.rl/bin/python -m pytest -q -m rl
.gpu/bin/python -m pytest -q -m gpu
.cpu/bin/python -m pytest -q -m ros
.cpu/bin/python -m pytest -q -m sitl
```

The suites passed 15, 3, 2, 1 and 1 tests respectively. The default CPU run skipped the three learning tests, which passed separately in .rl. See unit-final.log, ros-test.log and pytest-sitl.log. The last two commands start local simulation processes.

## Geometry and replay

Cloud and Frontier each ran 300 ticks on each of three two-room seeds (0–2). Mean final coverage of reachable free voxels was 92.54% and 100% respectively. All six episodes ended without a detected collision. Replaying seed 0 from observations.npz reproduced all 300 commands for each controller. See final-cpu/bench and final-cpu/{Cloud,Frontier}.log. These seeds vary doorway width. Ray queries support triangles, while solid collision checks use boxes. Coverage and collision results apply to this model.

The profile in final-gpu used 50 warmup steps followed by 200 timed steps. CUDA batch sizes were 1, 8, 32 and 128. The matched comparison at 32 environments used 153 rays per environment per tick.

| Geometry | Simulation and graph, transitions/s | Including evaluation, transitions/s |
|---|---:|---:|
| CPU | 3,140 | 889 |
| CUDA | 7,521 | 1,002 |

The graph and evaluator run on the CPU. Their cost limits end-to-end gains. See the profile JSON for synchronized timings, transfers and memory samples.

## Learning results

Each of cpu-train, gpu-train, masked-cpu and masked-gpu contains a 20,000-transition PPO run, model.zip, schema.json, actor.npz and training logs. PPO used CPU PyTorch. CPU simulation used eight environments with per-episode geometry. CUDA simulation used 32 environments sharing mesh seed 1234. The two configurations differ in more than hardware. Decisions cover up to two ticks, with a 300-tick horizon. Schema 2 masks invalid graph nodes. The earlier Runtime exporter rejects schema 2.

The NumPy actor check matched all 520 deterministic decisions across four checkpoints. The largest probability difference was 5.96e-8 (actors.json). The table uses heldout-cpu and heldout-gpu, each evaluated on CPU with seeds 300–302.

| Controller | Mean final coverage | Episodes with collision |
|---|---:|---:|
| Masked PPO trained with CPU geometry | 74.42% | 0/3 |
| Masked PPO trained with CUDA geometry | 92.26% | 3/3 |
| Random | 93.89% | 0/3 |
| Greedy graph | 89.94% | 3/3 |

These short runs verify training, checkpoint reload and inference. Neither learned policy outperformed random exploration on mean coverage. The small sample and collision results preclude a reliability claim. Regenerate overview.png and metrics.json with `.cpu/bin/python -m examples.framework_results runs/framework`.

## Sensor and telemetry evidence

The ROS 2 camera fixture delivered 302 depth frames over 30.098 simulation seconds with a 5 m reference surface (probe2). In two 60-step feedback experiments, Gazebo rendered depth at poses set by the Framework kinematic integrator. Cloud moved 5.757 m and increased coverage from 23.6% to 74.2% (gz-cloud1). The masked CPU policy moved 5.423 m and reached 65.0% (gz-graph1). Neither recorded a collision. These experiments used a standalone camera.

A separate PX4 SITL run used the X500 depth model in the exported two-room scene. The vehicle stayed disarmed. Earlier best-effort captures dropped frames. With reliable depth subscription and topic inspection moved outside sampling, sitl-final recorded 902 depth frames and 902 camera-info messages in 30.008 simulation seconds with no detected frame gaps. It received 2,202 odometry and 44 status messages. Missing ground station and startup power warnings remain in the logs. Replay of the sampled bag decoded 381 odometry, 61 depth and 44 disarmed status records. Sensor and PX4 timestamps retain separate clock domains.

```bash
.cpu/bin/python -m examples.export_sdf runs/framework/bench/Cloud0/manifest.json runs/repeat-room.sdf
scripts/check_sitl.sh runs/repeat-sitl runs/repeat-room.sdf
.cpu/bin/python -m examples.sitl_replay runs/repeat-sitl/bag runs/repeat-sitl/replay
```

No PX4 Offboard control, waypoint flight, heartbeat-loss injection, deployment or hardware validation was performed.

## Research integrations

Both native demos produced readable ROS 1 bags. [FUEL](../integrations/FUEL/reproduction_report.md) also ran on a point-cloud conversion of the shared scene. Offline scoring reached 100% reachable coverage but flagged 23 segments for possible clearance violations. Those flags are conservative estimates. [EPIC](../integrations/EPIC/reproduction_report.md) published 31 trajectories and logged 171 optimization failures. Its native scene lacks a matched coverage denominator. These runs establish integration and data capture. Paper-level performance remains unverified. The [later research update](../integrations/research-results.md) adds ARiADNE, TARE, FAEP and FALCON. A-TARE and Isaac Lab remain deferred.
