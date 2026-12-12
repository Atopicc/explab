# Closed-loop PX4 and Gazebo exploration

The Framework runs a headless Gazebo Harmonic world, the simulated X500 with PX4 v1.18.0, a local XRCE agent and a ROS 2 Jazzy node. The planner receives an EXPLAB observation and returns an ENU velocity and yaw rate. PX4 controls the simulated vehicle. Gazebo supplies the next pose and rendered depth. The runner never sets the vehicle pose after spawn.

## Reproduce

Run from the checkout root. Use a fresh output folder. The local install has the compiled simulator and message types. On another machine follow [environment setup](environment.md), then build the [ARiADNE integration](../integrations/ARiADNE/README.md) for the full suite. For an older installation run `scripts/build_observer.sh` once to generate the two additional ROS interfaces.

```bash
.cpu/bin/python scripts/fetch_scenes.py
.cpu/bin/python -m examples.run_sitl --agent NextView --world two_rooms --steps 50 --out runs/new-next
.cpu/bin/python -m examples.replay runs/new-next
.rl/bin/python -m examples.run_sitl --agent ARiADNE --world two_rooms --steps 50 --out runs/new-ariadne
scripts/check_exploration_sitl.sh runs/new-sitl-suite runs/framework/masked-cpu/model.zip
```

The batch script checks assets and runs episodes serially. It tests controller replay in separate processes and produces `episodes.csv` and `overview.png`. Only load a trusted PPO checkpoint. To train the example checkpoint under another path use the masked CPU flags in [check_framework.sh](../scripts/check_framework.sh). Pass its path to the suite as the second argument. The individual GraphPPO runner and replay accept `--checkpoint`. GraphGreedy, GraphPPO and ARiADNE use the .rl environment.

The original `scripts/check_sitl.sh` remains a separate disarmed telemetry test. Both runners reserve simulator instance 7 and share a checkout lock. The control runner creates its own Gazebo partition, ROS domain, topic namespace and PX4 working directory. It sends a local simulated ground station heartbeat and checks PX4 readiness before requesting normal arming. It stops the disposable simulation at the end of the horizon. There is no landing stage, external vehicle selector or Runtime integration.

## Scenes

The [fetcher](../scripts/fetch_scenes.py) checks SHA-256 hashes of three OSRF SDF files from revision `8163eb4`. They stay in the ignored .deps/scenes cache. The [importer](../examples/sitl_scene.py) converts their axis-aligned collision boxes to matching visual and physics geometry. Original mesh textures, plugins and dynamics are omitted.

* **library** uses eight [bookshelves](https://github.com/osrf/gazebo_models/blob/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/bookshelf/model.sdf) in four stacks.
* **depot** uses 42 [cartons](https://github.com/osrf/gazebo_models/blob/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/cardboard_box/model.sdf) in stepped stacks.
* **cafe** places the [café walls and vending machine](https://github.com/osrf/gazebo_models/blob/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/cafe/model.sdf) at original scale in a 10 × 24 × 3 m enclosure. The common floor replaces the model floor.
* **two_rooms**, **shelves** and **empty** use the existing EXPLAB geometry. All scenes except cafe measure 6 × 4 × 3 m.

## Interpretation

* Each trial starts a fresh simulator. The 50-step exploration window starts after takeoff near 1.5 m. The driver requests offboard velocity control, transforms ENU to NED and reverses yaw rate. The adapter caps translation at 0.55 m/s and yaw at 1.8 rad/s, slowing near the enclosure limits. The driver fails on mode loss, excessive timestamp skew or a missing planner response.
* The per-run X500 model uses a lighter 160 × 112 depth camera with 1.83 rad horizontal field of view at 15 Hz. RGB is disabled. The planner receives 17 × 9 calibrated rays sampled at about 5 Hz with a 3 m range. The driver pairs each frame with the nearest available Gazebo pose. Ground-truth pose and the fixed sensor offset are used for ray projection. The latest PX4 NED velocity is converted to ENU independently. This measures planning with simulated localization, without testing a localization algorithm.
* Frontier variants and NextView start with a known 1 m launch cube to account for the camera blind spot. It contributes no automatic coverage. The evaluator measures observed reachable free voxels at 0.25 m resolution and checks straight segments between samples against boxes inflated by 0.25 m. This check does not detect every possible physical contact.
* ARiADNE uses the authors’ verified weights and graph policy. The adapter projects observations within 0.35 m of flight height onto a horizontal grid, inflates observed obstacles, and scales each simulation metre to four policy metres. A waypoint follower tracks selected nodes while scanning in yaw. The controller does not receive the static scene map. This is an experimental 2D adaptation to flight.
* A successful episode writes a summary after receiving the terminal observation and checking the simulator exit. The suite also checks increasing time and positive coverage gain. Each folder holds the manifest, SDF, trajectory CSV, raw controller inputs and outputs in observations.npz, driver logs and PX4 ULog. Replay validates original controller commands before limiting. The CSV records limited commands and a final zero row for the terminal observation.
* TARE, FALCON, FAEP, FUEL and EPIC run in the [office SITL suite](office-sitl.md). It uses native ROS 1 planners, separate sensor adapters and its own replay checks.

## Local validation

These single-seed smoke tests use different layouts. The results do not establish a ranking or demonstrate full map completion.

![Top-down trajectories for the simulated runs](sitl-overview.png)

Nine simulations completed with 50 commands and 10 seconds of measured flight each. All 450 commands reproduced in open-loop replay within the 1e-6 tolerance. Maximum measured pose and camera skew was 8 ms. Startup power and ground station warnings appear before readiness in some PX4 logs. ARiADNE chose three waypoints in its episode. Cloud covered only a small part of the larger café during this horizon.

| Controller | Scene | Path (m) | Initial coverage | Final coverage |
|---|---|---:|---:|---:|
| ARiADNE | two_rooms | 4.31 | 23.67% | 97.73% |
| Cloud | cafe | 0.98 | 3.46% | 9.42% |
| Cloud | library | 1.81 | 25.42% | 81.04% |
| Frontier | two_rooms | 3.42 | 24.06% | 80.62% |
| GraphGreedy | two_rooms | 1.30 | 23.67% | 60.51% |
| GraphPPO | depot | 0.94 | 26.64% | 63.38% |
| NearestFrontier | two_rooms | 1.65 | 23.01% | 56.91% |
| NextView | two_rooms | 4.37 | 22.84% | 89.14% |
| UtilityFrontier | two_rooms | 3.60 | 22.91% | 66.41% |

The measurements came from individual runs and a serial loop under `runs/pxsuite`. The combined shell wrapper was syntax checked separately. Local tests passed for 29 CPU cases and three RL cases. The checkout excludes generated logs, weights and source caches.
