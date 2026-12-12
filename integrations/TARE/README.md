# TARE

[Paper and development environment](https://www.cmu-exploration.com/tare-planner) · [pinned ground planner](https://github.com/caochao39/tare_planner/tree/44500592b86138257273e0cab264e6a847ccefc7). The package manifest declares BSD. The repository also includes binary OR-Tools dependencies. Tested on x86-64 with the repository's melodic-noetic branch.

```bash
scripts/build_research.sh TARE
scripts/research_ros.sh TARE runs/tare-new --seed 0 --seconds 30
```

The Noetic overlay adds a missing C++ stack header and selects the environment's binutils. The runner starts roslaunch tare_planner explore_indoor.launch rviz:=false on a private master. Both the upstream global and local planners run. It replaces the external navigation stack with a flat, speed-limited point follower at z = 1.5 m. The fixture checks segments against padded boxes and counts rejected steps. Velocity is capped at 1 m/s. This does not model nonholonomic constraints, terrain slopes or aerial dynamics.

The adapter sends /state_estimation_at_scan odometry and /registered_scan in map coordinates. A 16-ring, 360-degree simulated scan has 12 m range and elevations from −25 to +15 degrees. The /terrain_map and /terrain_map_ext inputs are simplified XYZI subsets below 2.2 m, with height above floor encoded as intensity. Each /way_point target drives subsequent simulated movement. The runner saves sampled odometry and clouds in sample.bag, plus timed pose and waypoint arrays in trace.npz.

See the [run report](reproduction_report.md). The upstream finish signal is distinct from EXPLAB coverage. This integration does not implement A-TARE.
