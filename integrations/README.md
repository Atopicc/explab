# Research integrations

[PX4 Gazebo office flights](../docs/office-sitl.md) cover all five ROS planners. Use the [Jazzy build and checks](../docs/ros2-planners.md) for current office experiments. The table below describes the older standalone experiments.

[Exploration literature and benchmarks](../docs/exploration-papers.md) · [Experimental results](research-results.md)

| Planner | Executed scope |
|---|---|
| [TARE](TARE/README.md) | Original ground planner on a simulated XY follower |
| [FALCON](FALCON/README.md) | Upstream planning and ideal position feedback with EXPLAB depth |
| [ARiADNE](ARiADNE/README.md) | Released policy with the authors' 2D simulator |
| [FAEP](FAEP/README.md) | Adapted cost cache and FUEL simulation, shared scene |
| [FUEL](FUEL/README.md) | Native office demo and shared scene |
| [EPIC](EPIC/README.md) | Native Garage demo |

## Setup and verification

Run from the checkout root after preparing the [CPU, learning, bag and Noetic environments](../docs/environment.md). These experiments do not require Runtime. All fetched code and build workspaces are project-local. Pinning source commits and a checkpoint digest helps identify the tested versions. The complete setup has not been repeated on a clean machine.

```bash
scripts/build_research.sh ARiADNE
scripts/build_research.sh TARE
scripts/build_research.sh FALCON
scripts/build_research.sh FAEP
scripts/check_research.sh runs/new-research
```

The last command uses a fresh directory and runs the new planners sequentially. It requires working ROS 1 and CPU environments. It stops on a planner exit. Preserve the failed directory and use the individual run instructions to diagnose a failing seed. The original FUEL and EPIC runs have their own instructions above. Keep Catkin overlays in separate processes.

The lightweight matched suite only needs the CPU environment.

```bash
.cpu/bin/python -m examples.frontier_suite --out runs/new-cpu-comparison
.cpu/bin/python -m examples.replay runs/new-cpu-comparison/NextView0
```

## Deferred backends

[A-TARE](https://www.cmu-exploration.com/a-tare-planner) is deferred. No public aerial code revision was verified. A future adapter requires a released aerial planner, the matching navigation environment and a documented trajectory interface. Ground TARE is not substituted.

The optional Isaac Lab backend is deferred. This machine has 16 GB RAM and 6 GiB GPU memory. See [Isaac Sim 6.0.1 system requirements](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/requirements.html). The host falls below the 32 GB minimum system memory.
