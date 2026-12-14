# Source register and port boundaries · 来源及移植边界

Each link pins the source revision used by the build scripts. Upstream C++ is fetched locally. The build materializes selected source files under `.deps/ros2build/src`. The original decision logic stays in C++. Python publishes observations and tracks commands. Compare the generated code to its own pinned source before claiming parity.

各链接指向构建脚本锁定的版本。构建时下载上游 C++ 并将选定源文件转换至 `.deps/ros2build/src`。原决策逻辑在 C++ 中执行，Python 发布观测并跟踪指令。声称行为等价前须逐项比对生成代码与上游版本。

| Source · 来源 | Core retained · 保留的核心 | Adaptation · 适配内容 |
|---|---|---|
| [TARE](https://github.com/caochao39/tare_planner/tree/44500592b86138257273e0cab264e6a847ccefc7) | Local viewpoints, global tour · 局部视点与全局巡回 | Remaining-candidate indexing fix. Ground planner with synthetic terrain inputs and 1.5 m flight tracking. This is distinct from A-TARE. · 修复候选删除后的索引。地面版配合模拟地形输入与定高跟踪，区别于 A-TARE。 |
| [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL/tree/662dd23c7b52b258d3c4a0155ff6632118e8984f) | Incremental frontiers, tour and local refinement · 增量前沿、巡回及局部优化 | Launch free volume, degenerate-path retry, Eigen lifetime and serialized visualization · 起飞区初始化、退化路径重试、修复 Eigen 生命周期、串行可视化 |
| [FAEP](https://github.com/Zyhlibrary/FAEP/tree/5a59d0a04b527e2e93d0ac8c00111c74d6da288f) | Frontier-dependent costs and yaw planning · 前沿相关代价与偏航规划 | FUEL simulation utilities, cost cache rebuild, launch volume, queue ownership and measured restart after tracking error over 0.55 m · 复用 FUEL 仿真工具，重建代价缓存，初始化起飞区，修复队列锁，跟踪误差超过 0.55 米时由实测状态重规划 |
| [FALCON](https://github.com/HKUST-Aerial-Robotics/FALCON/tree/312eb4d32c6c7af1a482f94a0a204aa2bb150cca) | Connected decomposition and local ordering · 连通分解和局部排序 | Positive cost floor, odometry restart, Eigen and visualization fixes. Solver budget restored to upstream. · 正代价下限、里程计重启、Eigen 与可视化修复，恢复上游求解时间预算。 |
| [EPIC](https://github.com/Robotics-STAR-Lab/EPIC/tree/d73c3150e57d669ac21bcad5c859f52c2827c9ba) | LiDAR frontier and bubble graph planning · 激光前沿与气泡图规划 | Timer, yaw initialization and bubble ownership repairs. X500 sensor replaces MARSIM. · 修复计时器、偏航初始化和气泡内存所有权。使用 X500 传感器替代 MARSIM。 |
| [ARiADNE](https://github.com/marmotlab/ARiADNE/tree/ea8bc6adb967dff29438dae3df089f4ec9b42920) · [Weights · 权重](https://github.com/marmotlab/ARiADNE-ROS-Planner/tree/773ebcf60334b2a16a865f1207938f53fee92031) | Attention-based graph policy · 注意力图策略 | Separate 2D policy and projected observations in small scenes. Outside the five office planners. · 独立二维策略，小场景使用投影观测，不计入办公室五算法。 |

## Audit trail · 审计路径

- [Research fetcher · 研究代码下载](../scripts/build_research.sh) and [archive checks · 归档校验](../scripts/build_paper.sh) pin source commits, glog and geometry utilities. Inspect [compatibility patches · 兼容补丁](../scripts/paper_compat.py) and [FAEP queue patches · FAEP 队列补丁](../scripts/faep_compat.py).
- [Source lists · 源文件清单](ros2), [conversion · 转换](../scripts/port_ros2.py), [rclcpp adapter · 适配层](ros2/adapter.hpp) and [launch translation · 启动参数转换](../scripts/jazzy_planner.py) implement the supported ROS API subset. XML is input data. No ROS master runs in the Jazzy workflow. 这里只实现已使用的 ROS 接口子集。XML 仅作为配置输入，Jazzy 流程不启动 ROS 主节点。
- [PX4](https://github.com/PX4/PX4-Autopilot/tree/935addf1d6bec6e955b155494a52e7eb4b750eb3) · [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent/tree/73622810d984349b80bbac0ef55fc0b694d62222) · [OSRF geometry · 场景](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f) · [Tracking reference · 跟踪参考](https://github.com/WinstonJQ/FUEL-PX4-gazebo/tree/f689e29104ad8166259a6f9f338d86e2b64c720e).

## Redistribution · 再分发

Keep license files with downloaded sources. FUEL, FAEP and EPIC report GPL-3.0. TARE's package declares BSD and ships binary OR-Tools dependencies. FALCON's exploration manager lists TODO for its license. Review the embedded solvers, model terms and generated message definitions before distributing builds. No repository-wide license has been selected by the owner.

保留下载源码中的授权文件。FUEL、FAEP 和 EPIC 标注 GPL-3.0，TARE 包标注 BSD 并附带 OR-Tools 二进制依赖。FALCON 的探索管理包许可栏为 TODO。分发构建产物前须核查内嵌求解器、场景条款及生成消息定义。仓库所有者尚未指定项目整体许可证。

## Topological graph learning · 拓扑图学习

| Pinned source · 固定源码 | License file · 许可文件 | Scope · 范围 |
|---|---|---|
| [ARiADNE](https://github.com/marmotlab/ARiADNE/tree/ea8bc6adb967dff29438dae3df089f4ec9b42920) | No root license found · 未见根目录许可 | Single-agent informative graph · 单机器人信息图 |
| [Large-scale DRL](https://github.com/marmotlab/large-scale-DRL-exploration/tree/94c7f375adfecf1a06f22b5a93344a5f7bb76cc1) | No root license found · 未见根目录许可 | Updated ground-truth critic training variant · 更新版真值价值网络训练 |
| [IR²](https://github.com/marmotlab/IR2-Multi-Robot-RL-Exploration/tree/1ef6d224ae18503f4763c3cec20e05a737f95783) | Apache-2.0, LICENSE.txt | Intermittent connectivity, easy and difficult stages · 间歇通信、简单和困难两阶段 |
| [MARVEL](https://github.com/marmotlab/MARVEL/tree/318c2a6016d0f2d1dbb0dd08b3f8f8224b361e4c) | MIT, LICENSE | Four agents, constrained view, TRAIN_ALGO=3 · 四机器人、有限视场、训练模式 3 |

[Training guide](../docs/topology.md). Sources and maps stay local. Check data and model permissions separately before redistribution. The launcher imports original network, worker, graph, sensor and reward code. It adapts NumPy indexing and padding, fixes map ordering and selects the IR² curriculum. EXPLAB implements the discrete SAC updates in PyTorch. Synchronous process groups replace Ray scheduling, with JSON logs, bounded episodes, atomic saves and one learner device. New runs start from scratch even where upstream defaults to pretrained weights.

[训练指南](../docs/topology.md)。源码与地图留在本地，再分发前单独核对数据与模型许可。启动器使用原网络、采集器、图、传感器和奖励代码，适配 NumPy 索引和填充、固定地图顺序并选择 IR² 课程阶段。EXPLAB 用 PyTorch 实现离散 SAC 更新，采用同步进程组替代 Ray 调度，使用 JSON 日志、有限回合、原子保存和单设备学习器。即使上游默认加载预训练权重，本流程新任务也从头训练。
