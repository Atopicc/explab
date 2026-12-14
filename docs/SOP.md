# Reference operating procedure · 参考操作规程

## 1. Prepare a checkout · 准备工作区

Clone with Git, enter the checkout, and run these Bash commands at its root. The reference platform is Ubuntu 24.04 x86-64, Python 3.12, 16 GB RAM and an RTX 3060 Laptop with 6 GB VRAM. Allow roughly 40 GB free for a full build plus recording space. Gazebo GPU sensors need working EGL/OpenGL even headless. The desktop layout uses X11. Install missing host packages through your system administrator.

用 Git 克隆项目，进入仓库根目录，用 Bash 执行以下命令。参考平台为 Ubuntu 24.04 x86-64、Python 3.12、16 GB 内存、6 GB 显存的 RTX 3060 Laptop。完整构建建议预留约 40 GB，录像另计。无窗口模式下 Gazebo 的 GPU 传感器也需要 EGL/OpenGL。桌面布局使用 X11。请通过系统管理员安装缺少的系统包。

```bash
sudo apt-get update
sudo apt-get install git wget bzip2 build-essential python3.12-venv python3-pip python3-gi gir1.2-gtk-3.0 libgl1 libegl1 libxkbcommon-x11-0 libxcb-cursor0
git rev-parse HEAD
df -h .
python3 --version
```

## 2. Install and validate · 安装与验证

Pick one setup mode. The desktop mode includes the headless stack. Set `PYTHON` to a compatible interpreter if needed. Reduce `JOBS` to 1 for memory pressure on planner compilation. Avoid moving installed prefixes. Network access to GitHub, PyPI, micromamba and Conda channels is required during setup.

选择一种安装模式。桌面模式包含无窗口环境。如有需要，用 `PYTHON` 指定兼容解释器。规划器编译时内存不足可将 `JOBS` 降到 1。安装后不要移动环境目录。安装期间需访问 GitHub、PyPI、micromamba 和 Conda 软件源。

```bash
scripts/setup_office.sh desktop
.cpu/bin/python -m pytest -q
.cpu/bin/python scripts/check_port.py
scripts/ros2_env.sh ros2 pkg executables explab_planners
scripts/check_native_sitl.sh runs/smoke 100
scripts/check_ros2_suite.sh runs/replay runs/smoke
```

For headless use `scripts/setup_office.sh headless` as the first command. [Setup](../scripts/setup_office.sh) builds the CPU environment and bag reader, creates both Jazzy prefixes, builds the DDS agent, PX4, messages and planner executables, fetches hash-checked geometry and optionally installs RViz. All nine executables should be listed. FAEP publishes commands internally, so its separate trajectory server stays idle. Require five verified rows and five successful replays. A smoke test checks motion, timing and sensor integration. Full exploration is a separate experiment.

无窗口环境将首条命令替换为 `scripts/setup_office.sh headless`。[安装脚本](../scripts/setup_office.sh)依次配置 CPU 环境、数据包读取器、两个 Jazzy 环境，编译 DDS 代理、PX4、消息和规划器，下载并校验场景，可选安装 RViz。应列出九个可执行程序。FAEP 内部发布指令，独立轨迹服务器不启动。应得到五行验证记录及五次成功回放。短测检查运动、时间同步及传感器接入，完整探索另行评测。

## 3. Watch or record · 观看或记录

```bash
scripts/live_office.sh runs/live TARE FUEL FAEP FALCON EPIC
```

Wait through PX4 startup and takeoff. Gazebo follows the X500 from above. RViz shows observed surfaces in teal, measured path in yellow, vehicle in orange and command in pink. **Next planner** ends the current trial early. **Stop all** cancels the queue at the next airborne observation. Closing a viewer alone leaves the experiment running. Each planner starts in a fresh simulation. Use the following separate unattended sequence for measurement.

等待 PX4 启动及起飞。Gazebo 从上方跟随 X500。RViz 中青色为观测表面，黄色为实测航迹，橙色为飞行器，粉色为指令位置。**Next planner** 提前结束当前实验，**Stop all** 在下一次空中观测时终止队列。只关闭显示窗口不会结束实验。每个规划器均重新启动仿真。无人值守评测使用下列独立流程。

```bash
scripts/office_missions.sh runs/office
paths=(runs/office/{TARE,FUEL,FAEP,FALCON,EPIC})
.cpu/bin/python -m examples.native_report runs/office "${paths[@]}"
.cpu/bin/python -m examples.mission_report runs/office "${paths[@]}"
.cpu/bin/python -m examples.office_replay runs/office
.cpu/bin/python -m examples.office_diagnostics "${paths[@]}"
```

Inspect `verified.csv`, `comparison.csv`, `missions.png` and `replay.html` in the output directory. Open the HTML in a browser, click a map to enlarge it, and use Space to pause. The optional GTK viewer requires WebKit2 4.1. Keep failures and partial traces separately. Never fill missing completion times with stop times.

检查输出目录中的上述文件。在浏览器打开 HTML，单击地图放大，空格暂停。可选 GTK 查看器需要 WebKit2 4.1。单独保留失败记录和不完整轨迹，禁止以停止时间填充缺失的完成时间。

## 4. Tune and repeat · 调参与复验

```bash
.cpu/bin/python -m examples.tune_office runs/tuning --agents FAEP FALCON --profiles config/baseline.json config/office.json --steps 600 --repeat 3
EXPLAB_PROFILE=config/office.json scripts/office_missions.sh runs/confirm FAEP
```

Change one parameter group at a time in a copied JSON file. Use positive numeric values matching the generated YAML types. The trial runner copies profiles, alternates order between repeats and writes `trials.csv`. Compare coverage at a common time, path length, failure rate and time to 95% where reached. Keep sensor settings, tracking limits and compute load fixed within each algorithm. Confirm promising settings with longer independent runs. Record the commit, command, host, profile, node hashes and all stop reasons.

复制 JSON 后每次只修改一组参数。使用与生成的 YAML 类型一致的正数。试验程序复制配置，重复时交换先后顺序，并生成 `trials.csv`。在相同时刻比较覆盖率、轨迹长度、失败率和达到 95% 的时间。每个算法内保持传感器、跟踪限制和计算负载一致。对候选配置进行独立长测，记录提交号、命令、主机、参数、节点哈希和全部停止原因。

## 5. Recover and maintain · 排障与维护

| Symptom · 现象 | Action | 处理 |
|---|---|---|
| Missing planner · 节点缺失 | Inspect `worker.log`, `launch.log`, `traj.log` and generated YAML. Rebuild with `scripts/build_ros2.sh`. | 查阅节点日志与 YAML，重新构建。 |
| Blank viewer · 空白窗口 | Inspect `sim/gui.log`, `sim/follow.log`, RViz log and DISPLAY. Check domain 97 for slot 7 and wait for takeoff. | 检查显示环境、跟随服务和 RViz 日志，确认实例 7 的规划域为 97，等待起飞。 |
| Flight interruption · 飞行中断 | Check parent output, `driver.log`, `sim/px4.log`, `sim/gz.log` and last poses. Preserve the run and retry in a new directory. | 核对主进程及模拟器日志、末段位姿，保留现场，在新目录重试。 |
| Busy instance · 实例占用 | Wait for shutdown. Default slot 7 uses domains 87 and 97. Do not remove an active lock. | 等待退出。默认实例 7 使用域 87 和 97。不要移除活动锁。 |

Update both languages and the runnable commands in this SOP in the same change as any workflow modification. Run `.cpu/bin/python scripts/check_release.py` before submission.

工作流修改时须在同一次提交中同步更新本规程的中英文说明及可执行命令。提交前执行 `.cpu/bin/python scripts/check_release.py`。

## 6. Check a release · 发布前检查

For a quick profile comparison use 300 steps and one repeat. `config/falcon-timing.json` is a FALCON-only trial with longer replanning allowances. `config/doorways.json` changes FAEP optimizer settings. Keep the profile snapshots with the measurements. The [record](office-missions.md) distinguishes the original flights, paired checks and longer trials.

快速对照使用 300 步、一次重复。FALCON 专用配置延长重规划时间预算，门口配置修改 FAEP 优化参数。参数快照需与测量结果一起保存。[实验记录](office-missions.md)区分原始飞行、配对短测和长测。

```bash
.cpu/bin/python -m examples.tune_office runs/pair --steps 300 --repeat 1
EXPLAB_PROFILE=config/falcon-timing.json .cpu/bin/python -m examples.native_sitl FALCON runs/timing-check --mission --steps 300
.cpu/bin/python scripts/check_release.py
git diff --check
```

The CI check compares pull requests with the base commit and requires an SOP change for scripts, examples, profiles, ROS integration files or dependency locks. It checks language presence and tracked links. Review translation accuracy and instructions manually.

持续集成会将合并请求与基准提交对比。脚本、示例、参数、ROS 集成文件或依赖清单的修改须同步更新规程。自动检查双语文本存在性及链接，译文准确性和操作步骤仍需人工审核。

The release check used a clean CPU checkout and regenerated planner sources from cached, pinned downloads. The entire PX4 and ROS environment has been tested on the prepared host only. For an independent reproduction, retain the setup log and disclose reused caches.

发布检查使用全新 CPU 工作区，并通过缓存的锁定版本重新生成规划器源码。完整 PX4 与 ROS 环境仅在现有主机验证。独立复现时应保存安装日志并说明所复用的缓存。

## 7. Train graph policies · 训练图策略

After section 1, choose the CPU or CUDA path in the [training guide](topology.md). No office installation is needed. Start with the checks below. Use a fresh output path and verify nonzero training updates and a separate evaluation for each method. For a CUDA 13.0 server substitute `cu130` for the setup argument and `cuda` for the final check argument. The guide covers multi-worker jobs, held-out maps, checkpoint recovery and IR² transfer. Existing office settings, PPO weights and ARiADNE playback commands stay unchanged.

完成第 1 节后，按[训练指南](topology.md)选择 CPU 或 CUDA 环境，无需安装办公室仿真。先运行下列检查。使用新输出路径，确认每个方法的训练更新次数大于零，并有独立评估结果。CUDA 13.0 服务器将安装参数换为 `cu130`，检查命令末尾参数换为 `cuda`。多进程作业、留出地图、权重恢复及 IR² 迁移见指南。原办公室配置、PPO 权重及 ARiADNE 回放命令保持不变。

```bash
scripts/setup_topology.sh cpu
scripts/check_topology.sh runs/graph-check cpu
```

For optional small-scene transfer, complete section 2 and use the [GraphSAC command](topology.md) with an EXPLAB single-robot checkpoint. Verify the method, digest and decision count in `summary.json`. The default ARiADNE command continues to use the pinned upstream checkpoint.

若需迁移至小场景，先完成第 2 节，再用单机器人权重执行 [GraphSAC 命令](topology.md)。在 `summary.json` 中核对方法、摘要和决策次数。默认 ARiADNE 命令仍使用固定的上游权重。

### Live ARiADNE · 实时观看 ARiADNE

After desktop setup, run the pretrained policy in the 60 × 47 m Willow Garage office on X11. The overhead camera follows the X500. The GUI uses the existing ground plane and an inward-facing ceiling with unchanged collision boxes. The step budget is a time limit. Use Ctrl+C in the launch terminal to stop early. Omit `EXPLAB_GUI=1` for headless use.

完成桌面安装后，在 X11 环境的 60 × 47 米 Willow Garage 办公室运行预训练策略。俯视相机跟随 X500。界面沿用地面平面，天花板仅朝室内显示，碰撞盒不变。步数用于限制运行时长。可在启动终端按 Ctrl+C 提前停止。省略 `EXPLAB_GUI=1` 可无窗口运行。

```bash
scripts/setup.sh rl
scripts/build_research.sh ARiADNE
EXPLAB_GUI=1 .rl/bin/python -m examples.run_sitl --agent ARiADNE --world office --steps 4500 --out runs/ariadne-live
```

Use `--world two_rooms` for a small test. Office mode projects depth at 1.5 m into a 901 × 901 local grid referenced to (22, 29) m. The actor gets sampled depth within 3 m. Coverage measures visible reachable floor area using the separate office evaluator up to 8 m. This is an experimental fixed-height transfer of a 2D policy. A flight can stop on clearance violation or the upstream 360-node padding limit.

小场景测试使用 `--world two_rooms`。办公室模式将 1.5 米高度的深度数据投影到以 (22, 29) 米为参考点的 901 × 901 局部栅格。策略使用 3 米内的采样深度，办公室评测器独立统计 8 米内可见的可达地面面积。此功能是二维策略的实验性定高迁移。飞行可能因安全间距不足或上游 360 节点填充限制而结束。
