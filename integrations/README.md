# Research integrations

The two [FUEL](FUEL/README.md) and [EPIC](EPIC/README.md) builds use separate Catkin overlays. Run them separately. Both depend on the pinned Noetic environment and an Empy 3.3.4 override. Their native ROS bags can be re-read from the CPU environment with examples.bag_report. Logs retain upstream warning messages. Native path length, sensor data and coverage use different measurement assumptions across scenes.

[ARiADNE](https://github.com/marmotlab/ARiADNE/tree/ea8bc6adb967dff29438dae3df089f4ec9b42920) is deferred. The GitHub metadata at the checked revision did not identify a license. No copy is bundled. A future integration would first isolate the original 2D task, verify its environment and weights, then export graph observations for comparison. The local graph controller is an independent baseline.

[A-TARE](https://www.cmu-exploration.com/a-tare-planner) is deferred. No public aerial code revision was verified. A future adapter requires a released aerial planner, the matching navigation environment and a documented trajectory interface. Ground TARE is not substituted.

The optional Isaac Lab backend is deferred. This machine has 16 GB RAM and 6 GiB GPU memory. See [Isaac Sim 6.0.1 system requirements](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/requirements.html). The host falls below the 32 GB minimum system memory.
