# Graph exploration training · 拓扑图探索训练

These experiments use upstream 2D map simulators. A policy selects a neighboring graph node and, for MARVEL, a heading. The resulting checkpoints belong to this training interface. The five ROS 2 office planners and their recordings are unchanged. No PX4, Gazebo, ROS or external logging account is required.

实验使用上游二维地图仿真器。策略选择相邻图节点，MARVEL 同时选择航向。生成的权重文件供本训练接口使用。原有五种 ROS 2 办公室规划器及录像不变。无需 PX4、Gazebo、ROS 或外部日志账号。

| CLI | Robots · 机器人 | Policy and training · 策略与训练 | Maps · 地图 |
|---|---:|---|---:|
| [ariadne](https://arxiv.org/abs/2301.11575) | 1 | Attention over the observed informative graph, shared actor/critic observation · 在已观测信息图上计算注意力，策略与价值网络使用相同观测 | 5,663 |
| [large](https://arxiv.org/abs/2403.10833) | 1 | Authors’ updated privileged critic variant. Only the critic uses the ground-truth graph. This integration covers training on small maps, excluding large-map graph rarefaction at deployment. · 作者更新版特权价值网络，仅训练时的价值网络使用真值图。集成小地图训练，不含大地图部署时的图稀疏化 | 5,663 |
| [ir2](https://arxiv.org/abs/2409.04730) | 3–5 / 4–6 | Hierarchical graph, signal-dependent communication and implicit rendezvous · 分层图、信号强度通信模型和隐式会合 | 9,999 / 6,000 |
| [marvel](https://arxiv.org/abs/2502.20217) | 4 | Constrained field of view, frontier distributions and heading history, centralized critic with joint indices and ground truth · 有限视场、前沿分布与航向历史，集中式价值网络使用联合索引和真值 | 4,000 |

## Installation and validation · 安装与验证

Use the [SOP](SOP.md) host prerequisites. Run from the repository root. The scripts use Git over HTTPS and install Python 3.12 environments under `.deps/`. To select an interpreter with venv support, prefix setup with `PYTHON=/path/to/python3.12`. Choose one backend. For CUDA use a compatible NVIDIA driver, Python headers and GCC or Clang. Set `CC` to an absolute compiler path if needed. If no compiler is on PATH, the launcher checks `.deps/ros2plan/bin/gcc`. Existing environments containing CPU-only PyTorch remain separate.

按[操作规程](SOP.md)准备主机，在仓库根目录运行。脚本通过 HTTPS 获取 Git 源码，在 `.deps/` 下安装 Python 3.12 环境。需要指定带 venv 的解释器时，在安装命令前加 `PYTHON=/path/to/python3.12`。二选一安装。CUDA 需要兼容的 NVIDIA 驱动、Python 头文件和 GCC 或 Clang。必要时将 `CC` 设为编译器绝对路径。若 PATH 中没有编译器，启动器会检查 `.deps/ros2plan/bin/gcc`。已有的 CPU 版 PyTorch 环境不受影响。

```bash
# CPU
scripts/setup_topology.sh cpu
scripts/check_topology.sh runs/topology-cpu cpu
py=.deps/topology-cpu/bin/python
for m in ariadne large ir2 marvel; do "$py" -m scripts.check_topology_update "$m"; done
```

```bash
# NVIDIA CUDA 13.0
nvidia-smi
scripts/setup_topology.sh cu130
CUDA_VISIBLE_DEVICES=0 scripts/check_topology.sh runs/topology-gpu cuda
```

Each check runs three decisions with a minibatch of two, updates the networks, reloads the checkpoint and evaluates another map on CPU. The separate CPU comparison runs the pinned driver's minibatch block on the same transitions and verifies parameter agreement within 1e-7 after one update. This tests numerical compatibility for that batch. It cannot establish convergence or reproduce published scores.

每项检查运行三步决策，使用两个样本的小批量更新网络，重新加载权重并在 CPU 上评估另一张地图。独立的 CPU 对照检查在相同转移样本上执行固定版本的上游训练代码，验证单次更新后参数误差不超过 1e-7。该检查只验证这批样本的数值一致性，不能证明收敛或复现论文成绩。

## Server runs · 服务器训练

Example budgets below are starting points. Each command uses a fresh directory. CPU workers collect trajectories in synchronized groups. A single learner runs on the selected GPU. Start with two workers and a reduced batch if memory is limited. To run on CPU, use the CPU interpreter and replace `--device cuda` with `--device cpu`. Use separate processes, GPUs and output paths for independent jobs.

以下预算仅供起步。每条命令使用新目录。CPU 进程分组同步采集轨迹，单个学习器在指定 GPU 上更新。内存不足时先使用两个进程并减小批量。纯 CPU 运行时改用 CPU 解释器，并将 `--device cuda` 改为 `--device cpu`。独立作业应分别指定进程、GPU 和输出目录。

```bash
export CUDA_VISIBLE_DEVICES=0 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
py=.deps/topology-cu130/bin/python
for m in ariadne large ir2 marvel; do
  "$py" -m examples.topology train "$m" --device cuda --workers 4 \
    --episodes 10000 --seed 7 --map-count 3500 --save-every 32 --out "runs/$m-train" || break
  "$py" -m examples.topology eval "$m" --workers 2 --seed 91 \
    --map-offset 3500 --map-count 100 --episodes 100 \
    --checkpoint "runs/$m-train/checkpoint.pt" --out "runs/$m-val" || break
done
```

`--map-offset` is zero-based. The interval contains `--map-count` files and wraps at its end. Filenames sort lexicographically, descending for IR². These are local development splits of upstream training maps. Confirm actual filenames in the logs. Keep all seeds and ranges fixed across repeated comparisons. Datasets and sensor models differ between projects.

`--map-offset` 从零开始计数，连续选取 `--map-count` 个文件后循环使用。文件名按字典序排序，IR² 为降序。这里从上游训练地图中自行划分开发集。请通过日志核对真实文件名，重复对照时固定种子和区间。各项目的数据集和传感器模型不同。

### Continue or transfer · 续训与迁移

```bash
"$py" -m examples.topology train large --device cuda --workers 4 \
  --checkpoint runs/large-train/checkpoint.pt --episodes 2000 --seed 7 \
  --map-count 3500 --out runs/large-resumed
"$py" -m examples.topology train ir2 --difficulty difficult --device cuda \
  --workers 4 --checkpoint runs/ir2-train/checkpoint.pt --episodes 10000 \
  --map-count 3500 --seed 7 --out runs/ir2-difficult
"$py" -m examples.topology eval ir2 --difficulty difficult --workers 2 \
  --checkpoint runs/ir2-difficult/checkpoint.pt --map-offset 3500 \
  --map-count 100 --episodes 100 --seed 91 --out runs/ir2-difficult-val
```

Same-stage continuation restores actor, critics, target networks, learned temperature, optimizers and counters. Specify additional episodes and repeat the original settings. Replay and random sampling restart, so allow another warmup. IR² easy-to-difficult transfer retains networks and resets optimizers, counters and log temperature to the difficult-stage initialization. Only load trusted EXPLAB checkpoints. An interrupted run keeps the last completed atomic save. Inspect the last episode in the checkpoint before continuing.

同阶段续训恢复策略、价值网络、目标网络、温度、优化器及计数器。指定追加回合数并沿用原配置。经验池与随机采样重新开始，需要再次预热。IR² 从简单阶段迁移到困难阶段时保留网络，重置优化器、计数器并使用困难阶段的初始对数温度。仅加载可信的 EXPLAB 权重文件。中断后保留最后一次原子保存的文件，续训前核对其中的回合数。

## Outputs and limits · 输出及限制

- `config.json` records the revision and effective settings. The environment's `freeze.txt` captures installed packages. The default replay capacity is 10,000 transitions, warmup 2,000, batch 128 (MARVEL 256). Short tests need explicit `--batch 2 --warmup 2`. Check `new_updates` before interpreting any training result.
  `config.json` 记录版本和实际配置，环境中的 `freeze.txt` 记录安装包。经验池默认容量为 10,000 条，预热 2,000 条，批量 128（MARVEL 为 256）。短测请显式指定 `--batch 2 --warmup 2`，分析训练结果前先确认 `new_updates`。
- `episodes.jsonl` contains rollout wall seconds, seed, map, robot count, steps, stop reason, upstream free-space fraction and last update losses. MARVEL and IR² report the longest individual path. IR² uses grid cells, mean robot coverage and final connectivity. Other lengths use meters. Utility exhaustion can leave unseen space. IR² requires every robot to reach 99% for success.
  `episodes.jsonl` 记录采集耗时、种子、地图、机器人数量、步数、结束原因、上游自由空间覆盖率和末次更新损失。MARVEL 与 IR² 报告队内最长路径。IR² 使用栅格单位、各机器人平均覆盖率及最终连通状态，其他方法用米。效用耗尽时仍可能有未探索区域。IR² 要求每台机器人达到 99% 才算成功。
- `summary.json` aggregates valid rollouts and counts graph failures separately. IR² discards failed graphs from replay. For instance, a node with more than 30 neighbors exceeds its fixed action mask. Inspect `diagnostic` in failed episode records. The check fails when all rollouts fail. `checkpoint.pt` stores the latest training state. `source/` contains a patched local copy with linked maps. Keep this directory and all generated data outside Git.
  `summary.json` 汇总有效轨迹并单列建图失败次数。IR² 不将失败轨迹写入经验池。例如，邻居数量超过 30 的节点会超出固定动作掩码容量。可查阅失败回合的 `diagnostic` 字段。全部失败时检查返回错误。`checkpoint.pt` 保存最新训练状态。`source/` 包含局部兼容副本及地图链接，整个目录及生成数据均不提交 Git。

## Single-robot simulation transfer · 单机器人仿真迁移

Optional after [office installation](SOP.md). For an EXPLAB `ariadne` or `large` checkpoint, select GraphSAC in the existing small-scene PX4 loop. Use the topology interpreter from the setup above. The adapter loads the matching upstream actor and observation normalization, projects X500 depth onto the flight plane and uses the existing four-to-one policy scale. It records the upstream revision and checkpoint SHA-256. Simulation transfer changes the observations and motion model. Treat the result separately from map training and native office flights. IR² and MARVEL require team state and remain in their own simulators.

完成[办公室安装](SOP.md)后可选。对于 EXPLAB 训练的 `ariadne` 或 `large` 权重，在现有小场景 PX4 闭环中选择 GraphSAC。使用上文安装的训练环境解释器。适配器加载相应上游策略和观测归一化代码，将 X500 深度投影到飞行平面，沿用四比一的策略尺度，记录上游版本和权重 SHA-256。迁移后观测和运动模型发生变化，应与地图训练及原生办公室飞行分开评估。IR² 与 MARVEL 需要团队状态，保留在各自的仿真器中。

```bash
"$py" -m examples.run_sitl --agent GraphSAC --world two_rooms --steps 32 \
  --checkpoint runs/large-train/checkpoint.pt --out runs/large-sitl
```

## Local verification · 本地验证

On Python 3.12 and an RTX 3060 Laptop, the checks above passed for all four methods on CPU and CUDA with a batch of two. One CPU minibatch matched each pinned driver within the stated tolerance. CUDA continuation advanced `large` from 8 to 16 updates. The difficult IR² stage ran 8 updates on CUDA after transfer. Full training budgets and convergence remain unverified.

在 Python 3.12 和 RTX 3060 Laptop 上，四种方法均通过批量为 2 的 CPU 与 CUDA 检查。单个 CPU 小批量更新与各上游版本在上述误差范围内一致。`large` 在 CUDA 上续训，更新次数从 8 增至 16。IR² 迁移至困难阶段后在 CUDA 上完成 8 次更新。尚未验证完整训练预算及收敛情况。

An additional CPU run with `--episodes 2 --seed 7 --batch 8 --warmup 32 --map-count 3500` used the original horizons. IR² reached its step limit on the first map. The upstream worker rejected the second map (`img_9998.png`, step 88) for an edge mask shape mismatch. Keep these failures in the denominator when reporting reliability. The two single-robot checkpoints each completed a 32-step PX4 test in `two_rooms`, making three ARiADNE and two Large-scale DRL decisions. These short runs verify data flow only.

另一次 CPU 实验使用 `--episodes 2 --seed 7 --batch 8 --warmup 32 --map-count 3500` 和原始步数上限。IR² 在第一张地图达到步数上限，在第二张地图（`img_9998.png` 第 88 步）因边掩码形状不匹配被上游采集器跳过。报告可靠性时应将失败计入总回合数。两个单机器人权重分别完成了 `two_rooms` 中 32 步的 PX4 测试，ARiADNE 决策 3 次，Large-scale DRL 决策 2 次。短测仅用于验证数据流程。
