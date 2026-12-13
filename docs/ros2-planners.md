# Native ROS 2 planners for EXPLAB

The default Willow Garage runner builds and launches the five upstream C++ planners on ROS 2 Jazzy. Gazebo Harmonic, PX4 SITL and the planner processes stay on this host. There is no ROS master, ROS 1 bridge, MAVROS process or hardware connection in this path. The repository also retains the original, separate ROS 1 demonstration scripts.

## Run and verify

Start at the EXPLAB root. For a new host follow [environment setup](environment.md). On a prepared host the following commands rebuild, inspect the package, fly five short simulations and run an independent sensor replay. Choose new output directories each time.

```bash
scripts/build_ros2.sh
scripts/ros2_env.sh ros2 pkg executables explab_planners
scripts/ros2_env.sh ros2 interface show explab_planners/msg/PositionCommand
scripts/check_native_sitl.sh runs/office-jazzy-smoke 100
scripts/check_ros2_suite.sh runs/office-jazzy-replay runs/office-jazzy-smoke
```

For one long simulation use `EXPLAB_INSTANCE=7 scripts/office_missions.sh runs/new-long FUEL`. See [mission definitions and results](office-missions.md) for the complete comparison. To replay a single capture run `.cpu/bin/python scripts/check_ros2.py runs/new-long/FUEL runs/new-replay --frames 60`. The replay starts a fresh planner and observes its output. Upstream solvers and system scheduling can vary. The separate tracking replay in `examples.native_report` checks the recorded target-to-command calculation deterministically.

## Source and process boundaries

* [Build script](../scripts/build_ros2.sh) fetches pinned upstream trees or checks the cached copies. `EXPLAB_SOURCE_ONLY=1` skips Catkin. The [conversion script](../scripts/port_ros2.py) writes the selected C++ sources and headers under `.deps/ros2build/src`. Source lists, message definitions, the rclcpp adapter and the ament package are in [integrations/ros2](../integrations/ros2). Keep upstream license files with the downloaded sources. Binary builds stay in the local checkout.
* [adapter.hpp](../integrations/ros2/adapter.hpp) maps the subset of APIs used by these sources to rclcpp nodes, subscriptions, services, parameters, timers, clocks and logging. The planner algorithms still run in their original C++ implementations. Message filters synchronize the depth and pose inputs. The package generates Bspline, PositionCommand, PolyTraj and TakeoffLand with rosidl.
* [Jazzy launcher](../scripts/jazzy_planner.py) reads the pinned XML configuration as data. It translates supported includes, arguments, numeric substitutions, remaps and parameters into per-node YAML and ROS arguments. The recorded `planner.launch` is an input snapshot. No ROS 1 launch tool runs. This converter only covers the five known configurations.
* [Sensor worker](../scripts/native_planner.py) runs rclpy and starts installed executables in `.deps/ros2install/lib/explab_planners`. Solver files and relative output paths are isolated in the run folder. The planner domain is 90 plus the instance number. The planner defaults to Cyclone DDS. Set `EXPLAB_PLANNER_RMW` to override it. For ROS CLI inspection of the default instance, use `ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp scripts/ros2_env.sh ros2 node list --no-daemon` during the run.
* The simulator domain is 80 plus the instance number. The simulation driver runs in the separate Jazzy Gazebo prefix. It exchanges timestamped sensor packets and commands with EXPLAB through local pipes. PX4 exchanges ROS 2 messages via the Micro XRCE-DDS Agent. This retains two isolated Jazzy environments for the planner and simulator dependencies. The operator can select the previous Noetic worker with `EXPLAB_ROS=1` if the old workspaces are built.

| Planner | Input to native planner | Active executables | Output consumed by EXPLAB |
|---|---|---|---|
| TARE | Registered lidar, terrain clouds and odometry | TARE_node | /way_point |
| FUEL | Depth, optical pose and odometry | FUEL_node, FUEL_traj | /planning/pos_cmd |
| FAEP | Depth, optical pose and odometry | FAEP_node | /planning/pos_cmd |
| FALCON | Depth, transform and odometry | FALCON_node, FALCON_traj | /planning/pos_cmd |
| EPIC | Registered lidar and odometry | EPIC_node, EPIC_traj | /planning/pos_cmd |

The package also builds FAEP_traj. FAEP_node runs its own command thread, so starting that extra server would produce competing commands.

## Verification and failure cases

The replay suite checks the nine installed executables individually with ldd, checks that each launched planner process actually maps librclcpp and rejects ROS 1 libraries. Each output includes `libraries.txt`, loaded library paths in `*.maps`, binary hashes in `nodes.json`, generated YAML, logs and target history. An abnormal node exit, fewer than five nonempty targets, an unexpected command shape or nonfinite values fail the check. The short flight test additionally requires translation, new observed voxels and sampled obstacle clearance.

During migration, the tests exposed inconsistent clock types in the trajectory servers, a missing EPIC odometry parameter, invalid ownership of EPIC's bubble pool, a detached FAEP command thread, unsynchronized trajectory queue access, and dangling Eigen expressions during frontier splits. The build fixes are in [paper_compat.py](../scripts/paper_compat.py), [faep_compat.py](../scripts/faep_compat.py) and [port_ros2.py](../scripts/port_ros2.py). These changes keep native frontier selection and trajectory generation. Earlier attempts that returned targets before a shutdown crash are excluded.

The PX4 build selects the simulation executable. The EXPLAB server configuration already omits the optional video and optical flow plugins. The latter still requires the older OpenCV C API. This build does not validate those plugins or arbitrary upstream ROS 1 tools.

## Verification on the prepared Ubuntu host

All five installed planners passed the [short closed-loop checks](../runs/jazzy-release/verified.csv) and [sensor replay](../runs/jazzy-release/replay). The SHA-256 digests of the eight active executables matched across the loaded processes and installed files. The remaining FAEP trajectory executable passed the library check. The tests used 100 tracking intervals per planner over 20 simulated seconds. Offline verification checked all 505 observations and reproduced all 500 tracking commands. Maximum depth-to-pose skew was 8 ms.

During a repeat run, FALCON aborted when a detached visualization thread read spline data while it was changing. The Jazzy conversion now executes visualization on the planner executor in FALCON and FUEL. A separate [30 s FALCON repeat](../runs/jazzy-release/repeat-check/verified.csv) passed with 150 commands and a 6.11 m path. The failed attempt is preserved in `runs/jazzy-final-smoke/FALCON`.

The replay uses the first 60 packets per planner from older office captures. Early frames include initialization and waiting for the start signal. Error counts refer to log lines marked ERROR during the 20 s closed-loop tests.

| Planner | Valid replay targets / 60 | Short path (m) | Max XY displacement (m) | Error lines |
|---|---:|---:|---:|---:|
| TARE | 52 | 9.85 | 9.69 | 0 |
| FUEL | 49 | 5.50 | 3.10 | 6 |
| FAEP | 40 | 3.86 | 2.94 | 2 |
| FALCON | 49 | 5.27 | 2.71 | 23 |
| EPIC | 49 | 5.29 | 2.79 | 2 |

FALCON logged 19 planning overruns plus timing and grid diagnostics. The 30 s repeat also contained failed A* searches and collision warnings on candidate trajectories. FUEL and FAEP reported yaw, timing or search issues. EPIC reported two corridor checks. The sampled path clearance checks passed. These single trials do not establish reliability across repeated starts.

The [separate build test](../runs/jazzy-smoke/verified.csv) used PX4, the Micro XRCE-DDS Agent and px4_msgs rebuilt without a Noetic prefix. This earlier five-planner run reused the pinned Python and Jazzy environments, downloaded sources, scene cache and the planner package that preceded the visualization fix. All five 20 s captures passed the independent tracking replay. A fresh host installation has not been tested.

All 55 distinct automated tests passed on the experiment host. The selections covered 48 CPU checks, three learning checks, two CUDA checks, one ROS camera test and one unarmed SITL telemetry test. The [test records](../runs/jazzy-check) contain the five `*-release.xml` JUnit reports.
