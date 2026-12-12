# FUEL

[Upstream](https://github.com/HKUST-Aerial-Robotics/FUEL/tree/662dd23c7b52b258d3c4a0155ff6632118e8984f) · GPL-3.0 · [Paper](https://arxiv.org/abs/2010.11561)

The Noetic build uses its original SO3 simulator, odometry, depth renderer, planner and trajectory server. The default office scene ships in the upstream archive. Use the root directory and the environment in docs/environment.md.

```bash
scripts/build_paper.sh FUEL
scripts/run_paper.sh FUEL runs/new-office
.cpu/bin/python -m examples.paper_scene runs/new-cloud/manifest.json
scripts/run_paper.sh FUEL runs/new-common --common
.cpu/bin/python -m examples.fuel_evaluate runs/new-common/native.bag runs/new-cloud/manifest.json runs/new-common/score
```

The native command is roslaunch exploration_manager exploration.launch in the FUEL overlay. The wrapper starts a dedicated local master, then sends a simulation trigger after odometry, depth and planner subscription are present. Input topics include /state_ukf/odom in /simulator, /pcl_render_node/depth in world, and /pcl_render_node/sensor_pose in /map. Output is /planning/pos_cmd. Position axes in the common launch use the EXPLAB world coordinates. The exported 5 cm PCD samples all box faces. FUEL also generates floor points. The map bounds and initial coordinates come from the two-room test. The renderer uses rasterized points and a 5 m horizon. It differs from the 153-ray CPU camera.

scripts/paper_compat.py adjusts C++ defaults, include paths, catkin dependencies, library paths, timer lifetime and optional test configuration in the extracted workspace only. Build scripts use -fcommon for legacy C and the Noetic environment's NLopt 2.11.0. This differs from the upstream 2.7.1 recommendation. No paper performance claims follow from these runs.
