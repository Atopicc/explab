# Exploration methods and benchmarks · 探索方法与基准

This targeted reading list separates published comparisons from implementations. Only the five office planners in the [register](../integrations/README.md) run through the native Jazzy office pipeline. The [framework](framework.md) also has local frontier baselines and a separate ARiADNE experiment.

本清单区分论文对照和实际实现。只有[来源清单](../integrations/README.md)中的五种办公室规划器使用原生 Jazzy 办公室流程。[框架](framework.md)另含本地前沿基线与单独的 ARiADNE 实验。

| Paper or project · 文献或项目 | Main idea | 核心思想 |
|---|---|---|
| [Yamauchi, frontier exploration, 1997](https://ieeexplore.ieee.org/document/613851) | Seek the boundary of observed free space and unknown space. | 寻找已观测自由区与未知区交界处 |
| [Burgard et al., coordinated exploration, 2005](https://doi.org/10.1109/TRO.2004.839232) | Balance expected utility against travel cost and account for overlap between robots. | 平衡收益、旅行代价和多机观测重叠 |
| [Bircher et al., receding-horizon NBVP, 2016](https://www.research-collection.ethz.ch/entities/publication/ae2aefd8-1e86-4601-bb36-fa175be18481) · [code](https://github.com/ethz-asl/nbvplanner) | Grow a tree of candidate sensing poses, score information along branches and execute the first part. | 滚动时域树搜索，按沿途信息评价候选观测位姿 |
| [Schmid et al., online informative path planning](https://arxiv.org/abs/1909.09548) · [code](https://github.com/ethz-asl/mav_active_3d_planning) | Reuse a sampling tree across replans and evaluate accumulated gain against cost. | 跨周期复用采样树，计算累计增益 |
| [ERRT, tree-based next-best trajectory](https://arxiv.org/abs/2407.04386) | Combine exploration gain, feasible paths and actuation cost in local tree selection. | 兼顾探索增益、可行性与控制代价 |
| [FSMP](https://arxiv.org/abs/2502.20707) | Maintain an incremental roadmap from recorded fields of view and frontier samples, then search lazily and smooth. | 从已记录视场构建增量路线图并进行前沿采样 |
| [FUEL](https://arxiv.org/abs/2010.11561) · [code](https://github.com/HKUST-Aerial-Robotics/FUEL) | Update affected frontier clusters incrementally, order them globally and refine nearby viewpoints. | 增量维护前沿、全局排序和局部视点优化 |
| [FAEP](https://arxiv.org/abs/2302.02293) · [code](https://github.com/Zyhlibrary/FAEP) | Add frontier-dependent costs to tour sequencing and vary yaw during travel. | 前沿相关代价与航向联合规划 |
| [FALCON](https://arxiv.org/abs/2407.00577) · [code](https://github.com/HKUST-Aerial-Robotics/FALCON) | Use a coarse connected decomposition and coverage route to guide the order of nearby observations. | 连通空间分解与覆盖路线指导局部排序 |
| [TARE, RSS 2021 and Science Robotics 2023](https://www.cmu-exploration.com/tare-planner) · [code](https://github.com/caochao39/tare_planner) | Maintain dense local viewpoints alongside a coarse global representation. | 稠密局部视点与粗粒度全局规划 |
| [RACER](https://arxiv.org/abs/2209.08533) · [code](https://github.com/Robotics-STAR-Lab/RACER) | Decentralize exploration work allocation and local motion planning across several vehicles. | 多机分布式任务分配与运动规划 |
| [GBPlanner and OmniPlanner](https://github.com/ntnu-arl/gbplanner_ros) · [2026 paper](https://arxiv.org/abs/2603.04284) | Combine local graph exploration with global repositioning and robot-specific feasibility. | 局部图探索与全局重定位 |
| [EPIC](https://arxiv.org/abs/2410.14203) · [code](https://github.com/Robotics-STAR-Lab/EPIC) | Plan exploration in large LiDAR scenes while controlling computational cost. | 控制大场景激光探索的计算开销 |
| [ARiADNE, ICRA 2023](https://arxiv.org/abs/2301.11575) | Attention over an informative graph selects an adjacent viewpoint using a policy trained with soft actor-critic. Compare path length at matched completeness. | 利用注意力在信息图选择相邻视点 |
| [HEADER](https://arxiv.org/abs/2510.15679) | Hierarchical attention uses fine local and community-level global graphs with privileged training reward. | 分层注意力结合局部细节和全局社区信息 |
| [SCOPE, 2026](https://dongyuehuang.net/assets/pdf/Li2026_RAL2026.pdf) | A skeleton graph aims to reduce planning cost. Compare planning latency percentiles alongside overall time and coverage. | 骨架图降低规划成本，须同时比较计算和飞行时间 |
| [PTplanner, 2026](https://www.mdpi.com/2504-446x/10/3/217) | Incorporates prior information and topology into hierarchical exploration. | 结合先验信息和拓扑的分层探索 |
| [WOLF, 2026 preprint](https://arxiv.org/abs/2609.23656) | A recurrent world model predicts occupancy and visibility behind occlusions to propose additional frontiers. | 递归世界模型预测遮挡区占据情况和可见性 |
| [Path-aware frontier re-ranking, 2026](https://arxiv.org/abs/2611.09561) | Use a cheap shortlist and bounded RRT* evaluations to refine travel costs, then reuse the chosen path. | 候选筛选后以有限预算 RRT* 细化代价并复用路径 |

## Choosing a benchmark · 选择基准

- [FUEL I–II](https://arxiv.org/pdf/2010.11561) and [ARiADNE I](https://arxiv.org/pdf/2301.11575) include frontier and NBVP comparisons. ARiADNE uses TARE Local. 两者都使用前沿方法和 NBVP，ARiADNE 对照的是 TARE 局部模块。
- [FSMP](https://arxiv.org/pdf/2502.20707) and [EPIC](https://arxiv.org/pdf/2410.14203) include FUEL. Keep the [MARSIM](https://github.com/hku-mars/MARSIM) sensor pattern and geometry fixed when repeating lidar comparisons. 两者均包含 FUEL。复现激光实验时应固定扫描模式与几何。
- [SCOPE IV](https://dongyuehuang.net/assets/pdf/Li2026_RAL2026.pdf) and [PTplanner 2](https://www.mdpi.com/2504-446x/10/3/217) use FUEL, RACER and FALCON. Record team size and the availability of prior maps. 两者使用 FUEL、RACER、FALCON。记录机器人数量和可用先验地图。
- [CMU ground environments](https://arxiv.org/abs/2110.14573), [FALCON EPEE](https://github.com/HKUST-Aerial-Robotics/FALCON#custom-exploration-scenarios) and [ARiADNE maps](https://github.com/marmotlab/ARiADNE/tree/ea8bc6adb967dff29438dae3df089f4ec9b42920/maps) have different motion and sensing assumptions. Reserve independent maps for testing. 三类环境的运动与传感器假设不同。应保留独立测试地图。
