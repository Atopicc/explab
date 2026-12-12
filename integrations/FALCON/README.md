# FALCON

[Paper](https://arxiv.org/abs/2407.00577) · [planner revision](https://github.com/HKUST-Aerial-Robotics/FALCON/tree/312eb4d32c6c7af1a482f94a0a204aa2bb150cca). The exploration_manager package license is marked TODO at this revision. No upstream sources are redistributed. Check upstream terms, including the embedded tour solvers, before reuse.

```bash
scripts/build_research.sh FALCON
scripts/research_ros.sh FALCON runs/falcon-new --seed 0 --seconds 30
```

This isolated Noetic workspace builds the upstream mapper, planner, trajectory server, messages and poscmd_2_odom. It builds glog and ROS eigen conversions locally, includes tf_eigen.cpp, supplies a missing mutex header and disables optional libdw stack symbolization. It uses the existing Noetic NLopt and C++17 toolchain. The native launch would be roslaunch exploration_manager exploration.launch map_name:=classical_office and requires external renderer dependencies. The tested launch is generated from that file, removes its renderer and viewer, overrides bounds and camera settings, and retains its two-dimensional task decomposition. The original CUDA and Open3D renderers were not tested.

The feedback loop connects /planning/pos_cmd to the upstream ideal pose generator, uses /uav_simulator/odometry in world, and publishes /uav_simulator/sensor_pose and /uav_simulator/depth_image at matching timestamps. Camera coordinates are right, down and forward. EXPLAB uses analytical box intersections, 160 × 120 pixels, focal lengths 80 px and axial depth in mm. The mapper uses a 5 m horizon. The renderer traces to 8 m so rays beyond the mapping range can still clear free space. The simulated start is (4, 8, 1.5) with zero startup offset. This is a simulated position-command loop with ideal odometry.

The log includes the planner's own timings and diagnostics. sample.bag stores selected images, transforms and odometry. trace.npz stores timed positions, camera rotations and position commands. Check the [run report](reproduction_report.md) for the solver timeout and the retry.

The local build gives the SOP search 200 ms to return its best tour. The upstream outer one-second check is unchanged. Originally the inner search also had one second, leaving no room for setup or teardown in a full-budget search. The new limit can change the chosen route. See the reproduction record for runs with both configurations.
