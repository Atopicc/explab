# EXPLAB exploration comparison

[Paper review](../docs/exploration-papers.md) · [Comparison plots](../docs/exploration-comparison.png) · [Per-episode thresholds](../runs/research/cpu-four/thresholds.csv)

## Matched CPU experiment

All twelve runs used the same two-room generator, seeds 0–2, 300 ticks at 0.2 s, a 153-ray pinhole sensor, observed-only occupancy and 25 cm voxels. The metric counts reachable free 25 cm voxels. The layouts differ only in the doorway. The three frontier controllers use A* on a six-neighbor graph. The original controller favors distant approaches with a vertical penalty. The two frontier variants exclude already selected goals and cells less than three graph edges away to avoid repeatedly selecting the current pose. NearestFrontier minimizes graph distance. UtilityFrontier counts frontier voxels within five cells and divides by four plus graph distance. Both are local implementations inspired by the literature.

NextView is an independent adaptation of receding-horizon next-best-view planning. It samples at most 48 tree nodes in known, eroded free space. Each candidate uses one of eight yaw angles and sparse rays to count first visible unknown voxels. Branch gain discounts path length and previously visited locations. The controller executes the first edge of the best branch. The axis-aligned lattice, approximate visibility, fixed policy RNG seed 0 and movement controller differ from the original NBVP package. Only the scene seed changes here.

| Planner | Mean final | Mean coverage over time | Runs reaching 95% | Median first time to 95% | Mean path at 60 s |
|---|---:|---:|---:|---:|---:|
| NearestFrontier | 59.12% | 57.05% | 0/3 | Unreached | 27.27 m |
| UtilityFrontier | 98.63% | 79.76% | 3/3 | 42.8 s | 28.16 m |
| Original Frontier | 100% | 93.68% | 3/3 | 10.2 s | 33.48 m |
| NextView | 100% | 94.92% | 3/3 | 7.6 s | 27.95 m |

NextView reached 95% in 7.6 seconds on each doorway variant. The original Frontier reached 95% sooner than UtilityFrontier on all three seeds. UtilityFrontier reached 95% in 12.4 s on seed 2 and took 42.8 s on the others. All agents continued until timeout, so total distance includes motion after reaching a threshold. No collisions were detected. Each new CPU controller reproduced its 300 recorded seed 0 commands. The first prototype stalled at the current goal and is excluded from this table. Its logs remain in runs/research/frontiers.

On a separate shelves layout, seed 0, the final fractions were 65.12% for NearestFrontier, 95.40% for UtilityFrontier, 99.77% for Frontier and 99.92% for NextView. NextView reached 95% in 11.8 s, compared with 18.0 s for Frontier. The shelves generator has fixed geometry, so repeated seeds would not add independent layouts.

The thresholds file reports the first observed sample at 80%, 90% and 95%. Blank cells mean unreached. Time-average coverage integrates the curve using trapezoids and divides by observed duration. Comparing this value requires matching durations.

## Separate upstream experiments

* [ARiADNE](ARiADNE/reproduction_report.md) ran the released model on three supplied maps. It uses free cells and planar waypoint travel.
* [TARE](TARE/reproduction_report.md) used the upstream ground planner and a simple XY follower. All three trials returned home early.
* [FALCON](FALCON/reproduction_report.md) used its trajectory server with ideal position feedback. Two seed 0 trials aborted before the search budget adjustment. The chart shows the three revised trials.
* [FAEP](FAEP/reproduction_report.md) used the earlier FUEL simulation components. Two patched trials reached FINISH with clearance warnings.
* Earlier [FUEL](FUEL/reproduction_report.md) and [EPIC](EPIC/reproduction_report.md) runs used their own original or adapted simulation environments.

### Interpreting the two ROS visibility plots

TARE and FALCON use the same 24 × 16 × 3 m geometry, scaled by four horizontally from the CPU two-room scene. They start at (4, 8, 1.5) m. They differ in sensor, controller and planning problem. At every fifth pose and the final pose, examples.research_score casts synthetic rays from the recorded pose into the original scene. It retains every fifth LiDAR ray at 12 m range or every fourth image row and column at 5 m range. EXPLAB counts reachable free voxels along those rays. This measures sparse geometric visibility along the recorded trajectory. It cannot verify the planner's internal map or reproduce its own coverage statistic. Distances sum consecutive sensor poses. Flags test each segment against obstacles padded by 25 cm.

The timing harness uses a private ROS 1 master per run. Each recording directory retains trace.npz, manifest.json, steps.csv, summary.json, sample.bag and logs for completed runs. The raw runs and dependencies are local and gitignored. Recreate the chart with `.cpu/bin/python -m examples.research_plot runs/research-check --cpu runs/research/cpu-four`. The chart uses the three repeated TARE trials in runs/research-check/tare-{0,1,2} and FALCON trials in falcon-fixed-{0,1,2}. The combined script stopped on the original solver timeout. After the fix the affected ROS trials, expanded CPU suite and chart were rerun separately. For a new run see [setup and verification](README.md).
