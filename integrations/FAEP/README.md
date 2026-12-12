# FAEP

[Paper](https://arxiv.org/abs/2302.02293) · [planner revision](https://github.com/Zyhlibrary/FAEP/tree/5a59d0a04b527e2e93d0ac8c00111c74d6da288f) · GPL-3.0. The tested build combines the authors' planning packages with the [FUEL simulator](../FUEL/README.md) in a separate Noetic workspace. The original FAEP renderer expects CUDA. Using FUEL's CPU renderer enables the same exported scene and camera calibration as the earlier FUEL run.

```bash
scripts/build_research.sh FAEP
.cpu/bin/python -m examples.run_cloud --world two_rooms --seed 0 --steps 20 --out runs/faep-scene
.cpu/bin/python -m examples.paper_scene runs/faep-scene/manifest.json --paper FAEP
scripts/run_paper.sh FAEP runs/faep-new --common
.cpu/bin/python -m examples.fuel_evaluate runs/faep-new/native.bag runs/faep-scene/manifest.json runs/faep-new/score --paper FAEP
```

The upstream entry point is roslaunch exploration_manager exploration.launch. The common launch uses an exported PCD sampled every 5 cm and the manifest's initial pose. Only run one export or launch in this workspace at a time because common.xml, common.launch and common.pcd are shared by its runs. The map uses world ENU coordinates. The recorder samples /state_ukf/odom in /simulator, /pcl_render_node/depth and /planning/pos_cmd. The planner also receives /pcl_render_node/sensor_pose. Depth scoring uses interpolated poses, a maximum 100 ms odometry bracket and 16-pixel stride.

The build links NLopt explicitly, removes optional libdw and unrelated test executables, and redirects hard-coded result files to local relative paths. After a matrix bounds failure, scripts/faep_compat.py changed the extracted planner to rebuild every pairwise frontier cost and path before tour planning. This preserves the upstream cost function but adds quadratic work and can change path choices. The [run report](reproduction_report.md) separates the failed and patched runs.
