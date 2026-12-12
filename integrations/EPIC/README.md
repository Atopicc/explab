# EPIC

[Upstream](https://github.com/Robotics-STAR-Lab/EPIC/tree/d73c3150e57d669ac21bcad5c859f52c2827c9ba) · GPL-3.0 · [Paper](https://arxiv.org/abs/2410.14203)

Use a graphical session with OpenGL and the isolated ROS Noetic environment. From the checkout root run

```bash
scripts/build_paper.sh EPIC
scripts/epic_map.sh
scripts/run_paper.sh EPIC runs/new-garage
```

The script fetches the [original garage map](https://drive.google.com/drive/folders/1tuoVo8PL1m2cmmufkHpu4e7hK36WhJs3), validates its digest and links the local copy into MARSIM. Neither the map nor upstream sources are vendored. The native launch is roslaunch epic_planner garage.launch. The recorder starts a private master, uses the simulated waypoint trigger, and samples /quad_0/lidar_slam/odom in world, /quad0_pcl_render_node/cloud and /planning/pos_cmd. The upstream mapping, planning and dynamics remain active.

The compatibility script removes the optional RViz launch, links the local GLFW and PCL packages, updates the removed PCL header, uses a const comparator, and releases the synchronizer before destroying subscribers. The sensor timer lifetime follows main. These changes are isolated to the build copy. Trajectory length is summed over recorded odometry, including startup. No common-scene coverage is assigned to the garage.
