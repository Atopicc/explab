# Willow Garage exploration in PX4 Gazebo SITL

Five ROS 1 planners drive the same simulated X500 through EXPLAB. Each run starts a new Gazebo server, PX4 process, ROS 2 bridge and private Noetic master. The upstream planner receives measured simulator feedback. Its own motion simulator and position-to-odometry generator are excluded. No Runtime or hardware connection is involved.

## Run

Use the repository root and a new output path. The environments on this machine are prepared.

```bash
.cpu/bin/python scripts/fetch_scenes.py
.cpu/bin/python -m examples.run_sitl --agent EPIC --world office --steps 100 --out runs/new-epic
scripts/check_native_sitl.sh runs/new-office 100
```

For another installation, follow [environment setup](environment.md) and build the pinned [planner workspaces](../integrations/README.md). Run the following builds after updating an older checkout so the FAEP and EPIC changes are compiled.

```bash
scripts/build_paper.sh FUEL
scripts/build_paper.sh EPIC
scripts/build_research.sh FAEP
scripts/build_research.sh TARE
scripts/build_research.sh FALCON
```

The office runner supports TARE, FUEL, FAEP, FALCON and EPIC. The [original suite](sitl.md) retains its smaller scenes and controllers. The office map and launch are fixed. Live simulations vary with scheduling and upstream sampling.

## Scene and measurements

The [download script](../scripts/fetch_scenes.py) verifies the SHA-256 of the [OSRF Willow Garage collision mesh](https://github.com/osrf/gazebo_models/blob/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/willowgarage/meshes/willowgarage_collision.dae). The 13,348 source triangles use inches. The [importer](../examples/office.py) converts to metres, intersects walls at 1.5 m, rasterizes the resulting segments on a 10 cm grid and merges occupied cells into 1,177 rectangular prisms. Gazebo uses a single generated STL for both visuals and collisions. The 60 × 47 × 3 m enclosure has a common floor, ceiling and outer walls. This is a simplified single-level office. Openings, furniture and height changes away from the slice can differ from the original model.

* The launch point is (22, 29, 1.5) m after takeoff. Planner coordinates subtract (30, 23, 0) m so that the office fits the planners' centered maps. Gazebo supplies the body pose. The latest PX4 velocity is converted from NED to ENU. There is no SLAM error model.
* The driver samples approximately five times per simulated second. It checks pose and sensor timestamp differences in Gazebo time. The worker stamps each paired ROS 1 observation at receipt. The planners use ROS wall time. PX4 runs in offboard velocity mode. The tracking adapter follows position and yaw targets with a 0.55 m/s translation cap, 1.8 rad/s yaw rate cap and enclosure limits.
* A run fails on simulator or planner loss, a sampled segment inside a box inflated by 0.25 m, insufficient horizontal commands, less than 0.4 m horizontal displacement, or no increase in observed voxels. Segment checks cannot rule out every contact between samples. The simulation exits at the horizon without a landing sequence.
* Each output contains a manifest, SDF and STL, planner logs, PX4 ULog, trajectory CSV and compressed sensor packets. The CSV stores the planner target in planner coordinates and the limited command in ENU. A null target means the adapter requested zero velocity. The final row is a terminal sample.
* The [report](../examples/native_report.py) verifies frame count, timestamps, sensor payloads, positions, clearance, voxel counts and target-to-command replay. It does not rerun stochastic planning. The common visibility measure counts distinct 25 cm cells crossed by valid rays from a 17 × 9 depth subsample truncated to 3 m, including for lidar planners. It is neither a percentage of the building nor a measure of the planners' own maps.

## Planner adaptations

| Planner | Interface and changes |
|---|---|
| TARE | Registered 360 × 32 lidar cloud and a simplified terrain cloud with height as intensity. The ground planner chooses XY waypoints. The X500 holds 1.5 m and turns toward them. Pre-odometry targets are ignored. This is a planar adaptation, distinct from A-TARE. |
| FUEL | A synchronized 160 × 120 depth image and optical pose replace the point-cloud renderer. The native frontier planner and trajectory server generate position and yaw targets. It shares the launch-cube initialization below. FUEL uses 0.49 m inflation and clearance settings and 0.4 m/s planned speed to allow for tracking lag at doorways. |
| FAEP | The same depth interface feeds FAEP. The offset camera can leave the start cell unobserved. A [shared build patch](../scripts/paper_compat.py) seeds only the 1 m launch cube after EXPLAB checks it is clear. The standalone launch does not set this parameter. The earlier path cache repair is retained. |
| FALCON | The ROS transform and depth stream feed its voxel mapper. The hierarchical planner retains the 2D task configuration and earlier solver time budget. A start trigger is repeated while waiting for the first frontier. |
| EPIC | Registered lidar feeds the native mapping, bubble graph and trajectory optimizer. A [build patch](../scripts/paper_compat.py) uses the current yaw when a recovery segment has no previous yaw curve to sample. |

The lidar adapter removes near-field returns and the narrow band of X500 rotor-tip returns observed around 0.295 m above the body origin. The depth camera uses a 90° horizontal field of view with 80-pixel focal length. These adapters change the observation and tracking interfaces. No planner receives the office mesh or a substitute exploration policy.

## Validation

The five accepted flights used 100 tracking intervals each. Offline verification reproduced all 500 tracking commands and checked 505 observations including terminal samples. Maximum depth-to-pose skew was 12 ms. The flights establish closed-loop operation over a short window. None establishes full building coverage or reliability across repeated starts.

![Full office and measured trajectories](office-sitl.png)

| Planner | Flight (s) | Path (m) | Maximum XY displacement (m) | Observed cells | ROS error lines |
|---|---:|---:|---:|---:|---:|
| TARE | 20 | 9.54 | 9.11 | 5,599 | 0 |
| FUEL | 20 | 5.72 | 4.31 | 5,853 | 8 |
| FAEP | 20 | 6.15 | 3.71 | 8,862 | 4 |
| FALCON | 20 | 8.79 | 8.67 | 5,822 | 37 |
| EPIC | 20 | 8.38 | 8.24 | 5,262 | 0 |

The batch returned failure for FUEL before its mapper update. Two subsequent attempts stopped on clearance violations near a doorway and the floor. The accepted FUEL run uses a tracking adapter that retains 30 recent depth scans, limits motion toward observed surfaces inside 1.1 m with a 0.62 m stand-off, and caps speed at 0.35 m/s and yaw rate at 1.2 rad/s. Its planner retains responsibility for route and target selection. The final report combines this separate rerun with the four successful batch runs. Failed attempts remain in the local run directory. The entire batch was not repeated after the last FUEL change.

FALCON reported 33 timing overruns, three trajectory discontinuities and one grid diagnostic. FUEL and FAEP reported search, timing or yaw issues during replanning. Error counts are lines containing the ROS error marker in each planner log. Treat these as integration tests with distinct sensors and tracking limits.

Rebuild the local report with the following command.

```bash
.cpu/bin/python -m examples.native_report runs/office-final runs/office-final/{TARE,FUEL-braked,FAEP,FALCON,EPIC}
```
