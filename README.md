# EXPLAB · 三维自主探索仿真

EXPLAB runs TARE, FUEL, FAEP, FALCON and EPIC in a shared Willow Garage office using ROS 2 Jazzy, PX4 SITL and Gazebo Harmonic. Watch each flight in Gazebo and RViz, inspect recorded commands, or run the lightweight CPU experiments separately. This repository targets local simulation.

EXPLAB 在同一个 Willow Garage 办公室中通过 ROS 2 Jazzy、PX4 SITL 和 Gazebo Harmonic 运行五种探索算法。可在 Gazebo 和 RViz 中逐个观看实时飞行，检查记录的指令，或单独运行轻量 CPU 实验。项目面向本地仿真。

[Setup and SOP · 安装与操作规程](docs/SOP.md) · [Architecture · 架构](docs/interfaces.md) · [Planners · 算法来源](integrations/README.md) · [Measurements · 评测](docs/office-missions.md) · [Other experiments · 其他实验](docs/framework.md) · [Papers · 文献](docs/exploration-papers.md) · [Contributing · 贡献规范](CONTRIBUTING.md)

[Train and evaluate graph exploration policies · 拓扑图探索策略训练与评估](docs/topology.md) — ARiADNE, Large-scale DRL, IR², MARVEL · CPU / CUDA

## First run · 首次运行

Use Ubuntu 24.04 x86-64, Python 3.12 with pip and venv, Git and a working compiler toolchain. Run from the repository root in a path without spaces. Check the [SOP](docs/SOP.md) for system packages and GPU requirements. Use a new output directory for every command that creates a run.

请在 Ubuntu 24.04 x86-64 上使用带 pip 和 venv 的 Python 3.12、Git 和编译工具链。在路径不含空格的仓库根目录执行命令。系统软件包和显卡要求见[操作规程](docs/SOP.md)。每次实验使用新的输出目录。

**CPU only · 仅 CPU**

```bash
scripts/setup.sh cpu
scripts/check_cpu.sh runs/cpu-first
```

**Desktop simulation · 桌面仿真**

```bash
scripts/setup_office.sh desktop
.cpu/bin/python scripts/check_port.py
scripts/live_office.sh runs/first-live TARE FUEL FAEP FALCON EPIC
```

The window strip shows progress and lets you skip a planner or stop the queue. To run one algorithm, provide its name alone. For a server, replace `desktop` with `headless` and run `scripts/office_missions.sh runs/first-office EPIC`. A planner can stop with substantial unexplored space. See the [diagnostic record](docs/office-missions.md) before interpreting scores.

桌面控制条显示进度，可跳到下一个算法或停止队列。只提供一个算法名即可单独运行。服务器安装时将 `desktop` 换为 `headless`，然后执行 `scripts/office_missions.sh runs/first-office EPIC`。算法结束时可能仍有大量未探索区域，解读指标前请阅读[诊断记录](docs/office-missions.md)。

## Storage and ownership · 存储与来源

| Path · 路径 | English | 中文 |
|---|---|---|
| `shared/`, `framework/`, `algorithms/` | Data contracts, simulation, evaluation and local policies | 数据接口、仿真、评测及本地策略 |
| `integrations/ros2/`, `scripts/` | C++ build inputs, ROS adapters, fetch and launch scripts | C++ 构建输入、ROS 适配、下载及启动脚本 |
| `config/`, `examples/`, `tests/` | Profiles, experiments, regression checks | 参数配置、实验和回归测试 |
| `docs/*.lock` | Dependency pins stored in Git | Git 中的依赖版本清单 |
| `.deps/jazzy`, `.deps/ros2plan`, `.deps/rviz` | Local simulator, planner and viewer environments | 本地仿真、规划及可视化环境 |
| `.deps/PX4-Autopilot`, `.deps/dds`, `.deps/messages` | PX4, XRCE agent, generated messages | PX4、XRCE 代理及生成的消息 |
| `.deps/research`, `.deps/*-ws`, `.deps/ros2build`, `.deps/ros2install`, `.deps/scenes` | Source snapshots, workspaces, generated C++, executables and scenes | 源码快照、工作区、生成的 C++、可执行文件和场景 |
| `.cpu/`, `.gpu/`, `.rl/`, `runs/` | Local environments and outputs, excluded from Git with `.deps/` | 本地环境与结果，和 `.deps/` 一同排除在 Git 外 |

The [source register](integrations/README.md) distinguishes upstream code, compatibility fixes and simulation choices. Review licensing before redistribution. Runtime is outside the office workflow.

[来源清单](integrations/README.md)区分上游算法、兼容性修复及仿真设置。再分发前请核对授权。办公室实验无需 Runtime。
