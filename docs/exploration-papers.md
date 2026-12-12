# Exploration planners and benchmarks for EXPLAB

Literature review and implementation record · 12 December 2026

## Which comparisons answer which questions?

| Research question | Recommended comparators | What to hold fixed |
|---|---|---|
| Does a goal score improve exploration? | NearestFrontier, UtilityFrontier, EXPLAB Frontier, NextView | Occupancy update, vehicle, camera, horizon |
| Does tour planning improve depth-camera exploration? | FUEL, FAEP, FALCON | Renderer, camera, scene bounds, start, motion limits and stopping rule |
| Can a planner scale beyond a room? | EPIC, ERRT, GBPlanner, FSMP | LiDAR pattern, mapping resolution, compute, maximum runtime |
| Does learning improve viewpoint selection? | ARiADNE, closest and utility frontiers, NBVP, TARE Local | Same 2D maps, observation graph, sensing radius and termination |
| Does a hierarchy reduce ground travel? | Full TARE and a local-only ablation | Traversability, terrain inputs, local controller and return-home rule |

**Only the first row currently has a matched EXPLAB comparison.** Other rows are experimental designs. See the [integration record](../integrations/README.md) for the actual programs, revisions, commands and limitations. Runtime and physical vehicles are outside this study.

### How the shortlist was selected

I checked paper comparison sections and author-maintained repositories for geometric mapping of unknown space. Selection favors direct comparisons, accessible code and applicability to EXPLAB. Semantic object search, map-known coverage and standalone trajectory optimizers have different objectives. This is a targeted review, without a citation-count threshold or a claim of exhaustive coverage. A recent paper reporting the best result in a particular scene is evidence for that setup. A universal ranking would require matched conditions and independent replication.

| Evidence from published comparisons | Why it matters |
|---|---|
| [FUEL, Tables I–II](https://arxiv.org/pdf/2010.11561) compares against a rapid frontier method and NBVP. [ARiADNE, Table I](https://arxiv.org/pdf/2301.11575) uses nearest and utility frontiers, NBVP, TARE Local and a CNN. | Frontier variants and NBVP span both the geometric and learning literature. ARiADNE explicitly uses the local component of TARE. |
| [FSMP, experiments](https://arxiv.org/pdf/2502.20707) compares IPP, FUEL and FSample. [EPIC, simulation study](https://arxiv.org/pdf/2410.14203) compares FUEL, ERRT and M3. | FUEL is a useful reference across different sensor regimes. EPIC also shows why timeout and premature termination must be reported alongside speed. |
| [SCOPE, Sec. IV](https://dongyuehuang.net/assets/pdf/Li2026_RAL2026.pdf) includes FUEL, FAEP, RACER and FALCON. [PTplanner, Table 2](https://www.mdpi.com/2504-446x/10/3/217) includes FUEL, RACER and FALCON. | Two recent studies independently select the same three references. RACER is originally collaborative, so the team size and any single-robot modifications matter. |
| [WOLF](https://arxiv.org/abs/2609.23656) reports 10.9% shorter mean time than EPIC in Garage at similar coverage. [PTplanner](https://www.mdpi.com/2504-446x/10/3/217) reports 4.83–6.50% shorter exploration times than FALCON across three environments. | These are author-reported, scene-specific results. Neither establishes that one method wins across the other paper's scenes. |

## Methods

### Classical and sampling baselines

| Paper and source | Central decision | EXPLAB status and interpretation |
|---|---|---|
| [Yamauchi, frontier exploration, 1997](https://ieeexplore.ieee.org/document/613851) | Seek the boundary of observed free space and unknown space. | Local NearestFrontier variant uses the shortest graph path to a reachable approach cell. It uses 3D voxels and the existing EXPLAB controller. |
| [Burgard et al., coordinated exploration, 2005](https://doi.org/10.1109/TRO.2004.839232) | Balance expected utility against travel cost and account for overlap between robots. | Local UtilityFrontier implements a single-agent gain/cost heuristic. It omits robot coordination. |
| [Bircher et al., receding-horizon NBVP, 2016](https://www.research-collection.ethz.ch/entities/publication/ae2aefd8-1e86-4601-bb36-fa175be18481) · [code](https://github.com/ethz-asl/nbvplanner) | Grow a tree of candidate sensing poses, score information along branches and execute the first part. | Local NextView uses a randomized discrete tree and first-edge execution. It approximates visibility with sparse rays and uses the EXPLAB motion model. The original ROS package was not run. |
| [Schmid et al., online informative path planning](https://arxiv.org/abs/1909.09548) · [code](https://github.com/ethz-asl/mav_active_3d_planning) | Reuse a sampling tree across replans and evaluate accumulated gain against cost. | Reviewed. Separate volumetric exploration from reconstruction rewards. Record tree size and computation per decision. |
| [ERRT, tree-based next-best trajectory](https://arxiv.org/abs/2407.04386) | Combine exploration gain, feasible paths and actuation cost in local tree selection. | Reviewed. Useful for LiDAR comparisons where trajectory quality matters. Its actuation term cannot be reconstructed from EXPLAB's kinematic distance alone. |
| [FSMP](https://arxiv.org/abs/2502.20707) | Maintain an incremental roadmap from recorded fields of view and frontier samples, then search lazily and smooth. | Reviewed. Particularly useful for separating the cost of frontier detection from route optimization. |

### Hierarchy, frontiers and tours

| Paper and implementation | Distinguishing idea | EXPLAB status |
|---|---|---|
| [FUEL](https://arxiv.org/abs/2010.11561) · [code](https://github.com/HKUST-Aerial-Robotics/FUEL) | Update affected frontier clusters incrementally, order them globally and refine nearby viewpoints. | Existing native office and shared two-room runs. Shared scoring recorded conservative clearance flags. |
| [FAEP](https://arxiv.org/abs/2302.02293) · [code](https://github.com/Zyhlibrary/FAEP) | Add frontier-dependent costs to tour sequencing and vary yaw during travel. | [Planner integration](../integrations/FAEP/README.md) with FUEL simulation components. A useful ablation would count repeated corridor traversals and angular travel. |
| [FALCON](https://arxiv.org/abs/2407.00577) · [code](https://github.com/HKUST-Aerial-Robotics/FALCON) | Use a coarse connected decomposition and coverage route to guide the order of nearby observations. | [Upstream planner](../integrations/FALCON/README.md) with synthetic depth. Its map is volumetric, while the selected task configuration uses a planar decomposition. |
| [TARE, RSS 2021 and Science Robotics 2023](https://www.cmu-exploration.com/tare-planner) · [code](https://github.com/caochao39/tare_planner) | Maintain dense local viewpoints alongside a coarse global representation. | [Full ground planner](../integrations/TARE/README.md) with a flat EXPLAB follower. The [aerial A-TARE](https://www.cmu-exploration.com/a-tare-planner) and [multi-robot M-TARE](https://www.cmu-exploration.com/m-tare-planner) are separate systems. |
| [RACER](https://arxiv.org/abs/2209.08533) · [code](https://github.com/Robotics-STAR-Lab/RACER) | Decentralize exploration work allocation and local motion planning across several vehicles. | Reviewed. Requires a team scheduler, distributed map updates and accounting for communication and redundant coverage. |
| [GBPlanner and OmniPlanner](https://github.com/ntnu-arl/gbplanner_ros) · [2026 paper](https://arxiv.org/abs/2603.04284) | Combine local graph exploration with global repositioning and robot-specific feasibility. | Reviewed. The repository now describes OmniPlanner as GBPlanner 3.0. A historical GBPlanner experiment needs a matching revision. |
| [EPIC](https://arxiv.org/abs/2410.14203) · [code](https://github.com/Robotics-STAR-Lab/EPIC) | Plan exploration in large LiDAR scenes while controlling computational cost. | Existing native Garage run in MARSIM. Logs contain optimization failures. No common-scene coverage claim. |

### Learning and recent challengers

| Paper | Contribution and useful comparison | Availability in this checkout |
|---|---|---|
| [ARiADNE, ICRA 2023](https://arxiv.org/abs/2301.11575) | Attention over an informative graph selects an adjacent viewpoint using a policy trained with soft actor-critic. Compare path length at matched completeness. | [Authors' updated implementation and weights](../integrations/ARiADNE/README.md), tested in 2D. EXPLAB's earlier PPO experiment is independent. |
| [HEADER](https://arxiv.org/abs/2510.15679) | Hierarchical attention uses fine local and community-level global graphs with privileged training reward. | Reviewed. The [checked ARiADNE2 release](https://github.com/marmotlab/ARiADNE2-ROS-Planner/tree/4fb45cbbeac621339b054c863b15788d54663ee5) supplies terrain segmentation only. The full learned planner was unavailable there. |
| [SCOPE, 2026](https://dongyuehuang.net/assets/pdf/Li2026_RAL2026.pdf) | A skeleton graph aims to reduce planning cost. Compare planning latency percentiles alongside overall time and coverage. | Reviewed. Its comparison set motivates the FAEP and FALCON integrations. |
| [PTplanner, 2026](https://www.mdpi.com/2504-446x/10/3/217) | Incorporates prior information and topology into hierarchical exploration. | Reviewed. Report exactly what prior information is visible to each agent and include a no-prior control. |
| [WOLF, 2026 preprint](https://arxiv.org/abs/2609.23656) | A recurrent world model predicts occupancy and visibility behind occlusions to propose additional frontiers. | Reviewed. Predictions must stay separate from measured coverage. Split train and test by scene, with EPIC as the geometric comparator. |
| [Path-aware frontier re-ranking, 2026](https://arxiv.org/abs/2611.09561) | Use a cheap shortlist and bounded RRT* evaluations to refine travel costs, then reuse the chosen path. | Reviewed. Compare against graph distance at equal planning budgets. The local UtilityFrontier uses exact discrete path costs without RRT*. |

## Benchmark environments and evaluation design

* [CMU Autonomous Exploration Development Environment](https://arxiv.org/abs/2110.14573) provides the terrain, navigation and simulator context for ground exploration. Use its indoor, forest or tunnel scenario with the corresponding [TARE launch](https://github.com/caochao39/tare_planner/tree/44500592b86138257273e0cab264e6a847ccefc7/src/tare_planner/launch) for native comparisons. The EXPLAB fixture substitutes flat terrain.
* [FALCON EPEE](https://github.com/HKUST-Aerial-Robotics/FALCON#custom-exploration-scenarios) accepts point clouds or triangle meshes. Classical Office, Complex Office, Duplex Office, Octa Maze, DARPA Tunnel and Power Plant target different connectivity and vertical structure. Reuse the renderer and pose generator across competing planners before comparing their times.
* [MARSIM](https://arxiv.org/abs/2211.10716) · [code](https://github.com/hku-mars/MARSIM) supports point-cloud-based LiDAR simulation. [EPIC](https://arxiv.org/pdf/2410.14203) uses Cave, Garage and Campus. A scene name alone cannot establish equality of sensor patterns, map revisions or start states.
* [ARiADNE map collection](https://github.com/marmotlab/ARiADNE/tree/ea8bc6adb967dff29438dae3df089f4ec9b42920/maps) supports cheap 2D regressions. The supplied maps appear in the authors' training code. Report held-out generalization only with independently separated maps.

### Protocol for a publishable comparison

1. Freeze scene hashes, starts, random seeds, field of view, scan rate, range, pose quality, collision radius, speed, acceleration and timeout. Separate 2D cells, 3D reachable voxels and observed surfaces into distinct tables.
2. Run the same scene–seed pairs across methods. Use independent layouts alongside doorway variations. Keep development maps separate from held-out evaluation. Record failure on a timeout, crash or invalid output even if a retry succeeds.
3. Report time and distance to 80%, 90% and 95% measured coverage, fraction reaching each threshold, final coverage at a fixed horizon, area under the coverage curve, clearance violations, planner p50/p95 latency and peak memory. Report startup, return-to-home and active exploration separately.
4. Treat unreached thresholds as censored and include failure counts. Show paired differences with uncertainty over independent layouts. Never average only the fastest successful runs. Check that ground truth is only used by the simulator and evaluator.
5. Archive configuration, revision, checkpoint digest, topic definitions, raw trajectory, sampled observations and per-run logs. For learning, keep the inference budget separate from the training cost.

See [measured outcomes and commands](../integrations/research-results.md). None of these screening experiments establishes a new state of the art.

![Matched CPU results and separate 2D and ROS runs](exploration-comparison.png)

Only the top-left panel compares controllers under matched conditions. The other panels show runs within each planner's own setting. FALCON uses the revised 200 ms search budget. The [experiment record](../integrations/research-results.md) explains the denominators, failed trials and local adaptations.
