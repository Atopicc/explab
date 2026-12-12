# Framework environment

The tested host runs native Ubuntu 24.04.5 x86_64, 16 GB RAM and a 6 GiB NVIDIA RTX 3060 Laptop GPU. System Python lacks ensurepip. The existing .cpu, .gpu and .rl environments use the bundled Python 3.12.16. No system upgrade or system package install was needed. The downloaded environments, build copies and local runs are gitignored. On this checkout they occupy about 16 GB under .deps and 1.3 GB under runs/framework, excluding existing virtual environments. Keep the directories at the installed paths.

## Fresh checkout

Use a Python 3.12 interpreter that supports venv and pip. Set PYTHON to its executable if needed. These commands omit Runtime.

```bash
scripts/setup.sh cpu gpu rl
.cpu/bin/python -m pip install -r docs/bags.lock
scripts/prepare_ros.sh jazzy
scripts/prepare_ros.sh noetic
scripts/build_agent.sh
scripts/build_px4.sh
scripts/build_observer.sh
```

The PX4 script fetches the pinned source, builds its Python environment with docs/px4.lock and compiles the simulation target. It uses the Noetic environment's compiler tools with the Jazzy Gazebo libraries. Runtime environments are kept separate. Run all scripts at the repository root. The existing host was provisioned incrementally. The locked recipe has not been verified from scratch on another machine.

The CPU path uses NumPy box and triangle intersections. CUDA uses [NVIDIA Warp](https://github.com/NVIDIA/warp) 1.20.1 with its bundled tools. CPU-only PyTorch runs PPO even when geometry runs on CUDA. The four Python locks and optional bags lock are platform-specific. System ROS commands may still be absent from PATH. Use the scripts to activate the correct environment for each process.

## Simulation dependencies

Micromamba 2.10.0 installs isolated RoboStack environments. docs/jazzy.lock and docs/noetic.lock are explicit SHA-256 package lists. Noetic uses an additional Empy 3.3.4 override in build_paper.sh. That script patches extracted copies and uses distinct Catkin workspaces. The Noetic and Jazzy processes do not exchange ROS messages.

Gazebo Harmonic 8.10.0 and ros_gz_bridge 1.0.24 were tested. The bridge required an additional versioned Abseil library in .deps/bridge-libs. scripts/bridge_lib.py verifies the separate package. PX4 is pinned to [v1.18.0](https://github.com/PX4/PX4-Autopilot/tree/935addf1d6bec6e955b155494a52e7eb4b750eb3). The [matching middleware guide](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/docs/en/middleware/uxrce_dds.md) specifies Agent 2.4.3 for Jazzy. scripts/build_agent.sh uses revision 73622810d984349b80bbac0ef55fc0b694d62222 with Fast DDS 2.14.7, optional peer transport and agent logging disabled. The shared message build generates VehicleStatus and VehicleOdometry for the read-only observer. It also generates OffboardControlMode and TrajectorySetpoint for the separate [closed-loop simulator](sitl.md).

The SITL observer uses a local ROS domain, a private Gazebo partition and separate output folders. It omits unused optical-flow and video-stream plugins after loader errors in the first attempt. It keeps the stock X500 depth sensor. The common world adds the two-room boxes to the default terrain and targets half real time. The simulated vehicle remains disarmed. The simulator logs missing GCS and startup power warnings. No checks were overridden.
