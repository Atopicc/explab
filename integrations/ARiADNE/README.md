# ARiADNE

[ICRA 2023 paper](https://arxiv.org/abs/2301.11575) · [updated simulation and graph policy](https://github.com/marmotlab/ARiADNE/tree/ea8bc6adb967dff29438dae3df089f4ec9b42920) · [checkpoint source](https://github.com/marmotlab/ARiADNE-ROS-Planner/tree/773ebcf60334b2a16a865f1207938f53fee92031)

Run from the prepared EXPLAB root with CPU PyTorch in .rl. The build installs scikit-image 0.26.0 and copies the Python modules into a private execution directory. Two compatibility edits replace removed NumPy 2 APIs for padding and array assignment. The simulator repository has no top-level license at this revision. The ROS repository includes an MIT license. No upstream code, maps or weights are included in Git. Review permissions before redistributing any of them.

```bash
scripts/build_research.sh ARiADNE
.rl/bin/python -m examples.ariadne --map 1 --seed 0 --steps 128 --out runs/ariadne-new
```

This invokes the authors' Env, Agent, PolicyNet and stochastic waypoint selector in a dedicated process. The native driver trains via Ray. This adapter uses inference only, bypassing Ray and training buffers. The checkpoint is SHA-256 checked, loaded with weights_only and matched strictly against the network. Map numbers identify PNG files independently of filesystem enumeration. Inputs are the local belief grid and robot position in meters, with origin at the start. Outputs are XY waypoints. There are no ROS topics in this mode.

Cells are 0.4 m, graph spacing is 4 m, and the simulated sensor radius is 16 m. The run ends at zero remaining graph utility or the decision limit. steps.csv records XY, path length, free-cell fraction and observation/selection latency. The latter excludes map updates. summary.json includes the weight digest. The supplied maps are development examples. See the [run report](reproduction_report.md).
