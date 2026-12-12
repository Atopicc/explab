# FALCON execution record

Ten Catkin targets built with warnings. The original planning modules ran in a simulated feedback loop with EXPLAB depth. The upstream EPEE rendering demo and paper benchmarks were not run.

The 20-second pilot in runs/research/f1 recorded 1,835 commands and 29.62 m of sampled motion. In the first 30-second series, seed 0 aborted during concurrent workloads. The SOP solver took 1.0216 s, above the upstream 1.0 s assertion. See runs/research/falcon-0/launch.log. The assertion remains intact. Seed 0 completed when retried separately. This does not isolate the cause of the failure.

| Run under runs/research | Position messages | Distance | Sparse visibility |
|---|---:|---:|---:|
| falcon-0 | Aborted | — | — |
| falcon-retry-0 | 2,828 | 41.20 m | 57.32% |
| falcon-1 | 2,834 | 45.07 m | 64.90% |
| falcon-2 | 2,836 | 51.35 m | 53.20% |

The three completed runs contained 300 frames each and began at about 5.75% visibility. No padded-box violations were detected between sampled poses. Logs include planning overruns, trajectory time lower-bound errors and a position discontinuity. Counting startup commands alone cannot demonstrate motion. The sampled distances and changing visibility establish feedback. See [commands](README.md) and [scoring](../research-results.md).

## Revised search budget

A sequential verification run reproduced the same abort at 1.01602 s in runs/research-check/falcon-0. The outer limit includes graph construction and extracting the incumbent, whereas the internal solver previously used one second for search alone. With the internal search set to 200 ms, all three 30-second runs completed. Results below are from runs/research-check/falcon-fixed-{0,1,2}.

| Seed | Commands | Distance | Sparse visibility |
|---|---:|---:|---:|
| 0 | 2,830 | 50.33 m | 62.91% |
| 1 | 2,837 | 44.14 m | 74.76% |
| 2 | 2,831 | 48.04 m | 63.07% |

Each run recorded 300 frames. Planner overruns and position discontinuities remain. Seed 2 detected a potential collision before trajectory publication and replanned. Offline scoring found zero flagged segments on the observed positions. A sampled trace does not rule out contact between observations. The search limit changes the optimization budget, so timing and route quality should be attributed to this build only.
