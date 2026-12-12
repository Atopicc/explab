# FAEP execution record

The first simulated run under runs/research/faep failed in FrontierFinder::getFullCostMatrix. The Eigen row bounds assertion fired after the frontier count fell to two. The bag contains partial motion despite the crash. The recorder now rejects a ROS process death. The [build adaptation](README.md) resets both pairwise cost and path lists and recomputes all pairs with the upstream cost function. Eigen bounds checking stays active.

| Patched run | Depth frames paired | Path length | Final reachable coverage | Flagged segments |
|---|---:|---:|---:|---:|
| runs/research/faep-final | 57 | 13.99 m | 99.93% | 33 |
| runs/research-check/faep | 57 | 11.44 m | 99.83% | 16 |

Both runs reached FINISH and exited cleanly. These runs use the same seed 0 geometry, 2,864 reachable voxels, 20 seconds after the trigger plus startup, and sampled depth and odometry. Results differ with asynchronous simulation timing. The logs contain yaw, search and trajectory lower-bound errors. Flagged segments intersect conservatively padded boxes. They can be consecutive samples of one event and do not measure contact count. The original CUDA demo and paper metrics were not reproduced.
