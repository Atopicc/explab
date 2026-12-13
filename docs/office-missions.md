# Office exploration missions

Run all five planners on the same [Willow Garage scene](office-sitl.md) from the repository root. Rebuild the pinned workspaces once after updating. Choose a fresh directory for each experiment.

```bash
scripts/build_ros2.sh
.cpu/bin/python scripts/fetch_scenes.py
scripts/office_missions.sh runs/new-missions
paths=(runs/new-missions/{TARE,FUEL,FAEP,FALCON,EPIC})
.cpu/bin/python -m examples.mission_report runs/new-missions "${paths[@]}"
.cpu/bin/python -m examples.native_report runs/new-missions "${paths[@]}"
```

Append one or more planner names to the mission script to run a subset. The default PX4 instance is 7. Instances 6, 8 and 9 can be selected with EXPLAB_INSTANCE for concurrent runs of **different** planners. Each has its own PX4 working directory, Gazebo partition, DDS domain, UDP ports, lock and planner domain. The Jazzy launcher isolates the upstream solver files inside each run folder. Planners use ROS wall time and load can affect their behavior.

## ROS 2 long missions

None of the five flights observed 95% or 100% of the reachable floor. The table gives elapsed simulation time at the stop. Time to full coverage remains unknown. TARE reported a return home and EPIC repeatedly reported no frontier. The other three stopped after sustained low displacement.

| Planner | Final coverage | Visible m² | Elapsed s | Path m | At 70 s | Stop |
|---|---:|---:|---:|---:|---:|---|
| TARE | 13.90% | 275.14 | 121.6 | 46.09 | 11.68% | planner finish |
| FUEL | 37.96% | 751.14 | 769.2 | 245.30 | 11.65% | stationary |
| FAEP | 15.04% | 297.70 | 301.8 | 71.72 | 9.42% | stationary |
| FALCON | 15.89% | 314.40 | 203.8 | 54.90 | 10.10% | stationary |
| EPIC | 13.16% | 260.36 | 70.0 | 26.38 | 13.16% | planner finish |

FUEL saw the most area by the end of its 769.2 s run. At the shared 70 s mark, EPIC had the highest observed fraction. The sensors have different fields of view. These five single trials cannot establish an algorithm ranking.

![Reachable floor visibility and measured paths](office-jazzy.png)

Teal shows observed reachable cells, blue-gray shows the rest of the reachable area, dark lines show walls and red lines show measured trajectories. The dashed line in the plot marks the common time.

The [metrics](../runs/jazzy-comparison/comparison.csv) were recomputed from 7,337 sensor packets. [Independent tracking verification](../runs/jazzy-comparison/verified.csv) reproduced 7,332 commands across the five recordings. The maximum camera-to-body timestamp difference was 8 ms. The log counts include planner search failures and timing overruns. Sampled clearance passed in these recordings.

The long flights preceded the last change to serialize visualization in FUEL and FALCON. A repeat short test exposed a visualization race in FALCON. See the [Jazzy test record](ros2-planners.md) for checks on the updated binaries. Long mission times describe the captured runs and may change after this fix.

Captures under `runs/jazzy-comparison` link to TARE and EPIC from `runs/jazzy-office` and to FUEL, FAEP and FALCON from `runs/jazzy-fixed`. The first FUEL and FALCON flights used an unstable Eigen expression in frontier splitting. The first FAEP flight hit a trajectory queue race. Those attempts are excluded. Both original and repeat logs are retained.

## Flight stack

Gazebo Harmonic simulates an X500 with PX4 SITL. The [native ROS 2 Jazzy nodes](ros2-planners.md) receive Gazebo observations and return a waypoint or trajectory command. The adapter transforms ENU commands into NED and sends velocity and yaw rate via ROS 2 OffboardControlMode and TrajectorySetpoint through Micro XRCE-DDS. Gazebo provides body pose and PX4 provides measured velocity. The driver sends a local MAVLink heartbeat with pymavlink. PX4's simulator command interface requests mode and arming. No MAVROS or px4ctrl process runs in this stack.

The [WinstonJQ reference](https://github.com/WinstonJQ/FUEL-PX4-gazebo/tree/f689e29104ad8166259a6f9f338d86e2b64c720e) uses a different Iris camera model, Gazebo 11, MAVROS and [px4ctrl](https://github.com/WinstonJQ/FUEL-PX4-gazebo/blob/f689e29104ad8166259a6f9f338d86e2b64c720e/src/realflight_modules/px4ctrl/src/controller.cpp). Its feedback plus feedforward design informed the addition of desired trajectory velocity to position feedback for the depth planners. PX4 closes the velocity loop here. Retain the simulated X500 depth camera intrinsics.

## Interpreting results

* The denominator is 197,881 reachable 10 cm floor cells, or 1,978.81 m². On a 5 cm subgrid, inflate the extruded obstacles and exterior by 25 cm in XY and flood-fill from takeoff with four-neighbor connectivity. Include a floor cell when any subcell is reachable. The mask includes connected perimeter space inside the simulator enclosure. It excludes disconnected rooms and narrow gaps. This models the benchmark clearance, not the full swept rotor footprint.
* The numerator counts those cells intersected by measured near-horizontal rays projected onto XY, sampled every 5 cm to 8 m or the first return. Depth planners use rows 54, 60 and 66. Lidar planners use vertical angles within 0.08 rad of horizontal. Only finite returns beyond 30 cm count. The extra tracking lidar on depth vehicles never contributes to their coverage or planning. This measures planar visibility, not volumetric map accuracy. The 360° lidar and 90° depth camera have different initial visibility.
* Elapsed time uses Gazebo timestamps from the first airborne packet through the last retained sample. Distance sums Euclidean 3D displacement between successive measured body poses at about 5 Hz. It includes hover drift, recovery and finish confirmation. Equal-time scores use the last sample at or before the shortest run's duration.
* A planner finish requires a finish indication in the ROS log for eight simulated seconds without a logged transition back to active planning. A stationary stop means less than 50 cm span on each horizontal axis over 150 samples. The hard ceiling is 18,000 commands. The driver exits the simulation at the stop. Only observation of every reachable cell qualifies as full coverage. Check mission.json for the stop reason. An unsuccessful run can leave a partial capture. Require summary.json and a successful exit before accepting it. Process success indicates that the flight was recorded.
* Each report row describes one stochastic flight. Trials were used to diagnose and tune the integrations. Different sensors, tracking limits, CPU load and solver randomness prevent a controlled ranking of the core algorithms.

## Repairs tested

TARE samples the remaining candidates after deletion and uses a 40 cm indoor viewpoint grid. FUEL and FAEP retry planning when shortening collapses a path below the polynomial fitter's minimum. Their indoor configuration admits smaller frontier clusters. FALCON bounds tiny nonnegative grid costs, increases planning time allowances, and reinitializes from odometry when its planned start is over 35 cm away. EPIC uses smaller bubbles and frontier clusters for doorways.

The mission tracker limits closing velocity using local lidar for TARE, FUEL, FAEP and FALCON. FUEL and FAEP also use depth braking. FALCON groups similar surface directions to allow motion along walls. FAEP and FALCON can rotate for six seconds after about eleven seconds of limited displacement. The latest recovery also attempts a short retreat toward a previously occupied position at most once per minute. Planner goals still come from the native nodes. The evaluator never supplies the floor plan or unexplored regions to the planners.
