# Additional experiments · 其他实验

These independent workflows reuse the framework. Keep CPU coverage, the 2D learning benchmark and office visibility in separate result tables. Run commands from the repository root after the corresponding setup in the [SOP](SOP.md).

以下独立流程复用框架。CPU 覆盖率、二维学习基准和办公室可见面积须分表报告。按[操作规程](SOP.md)完成对应安装后，在仓库根目录执行命令。

## Geometry and policies · 几何与策略

```bash
scripts/setup.sh cpu
scripts/check_cpu.sh runs/check-cpu
.cpu/bin/python -m examples.frontier_suite --out runs/frontiers
.cpu/bin/python -m examples.replay runs/frontiers/Frontier0
.cpu/bin/python -m examples.custom_agent --out runs/custom --steps 20
```

The matched comparison uses NearestFrontier, UtilityFrontier, Frontier and NextView. They share the simulation, grid and horizon. Keep sensor dropout seeds independent from motion and report all test seeds. The built-in CPU world uses 0.25 m collision padding and checks the complete centre segment. The default scan has 17 × 9 rays.

四种策略共享仿真、栅格和时间上限。传感器丢失随机种子应与运动独立，报告所有测试种子。内置 CPU 世界将障碍物膨胀 0.25 米并检查完整中心线段，默认扫描包含 17 × 9 条射线。

[Train and evaluate graph exploration policies · 拓扑图探索策略训练与评估](topology.md) — ARiADNE, Large-scale DRL, IR², MARVEL · CPU / CUDA

## CUDA and learning · 加速与学习

```bash
scripts/setup.sh gpu rl
scripts/check_gpu.sh runs/gpu-check
.rl/bin/python -m pytest -q -m rl
.rl/bin/python -m examples.train_graph --backend cpu --num-envs 8 --steps 20000 --seed 1 --macro 2 --masked --out runs/policy
.rl/bin/python -m examples.eval_graph --checkpoint runs/policy/model.zip --seeds 300 301 302 --out runs/policy-test
scripts/build_research.sh ARiADNE
.rl/bin/python -m examples.ariadne --map 1 --out runs/ariadne-1
```

Warp accelerates geometry. PPO uses CPU PyTorch. The graph policy selects one of 18 candidates or a scan. Schema 2 masks invalid moves and is restricted to the framework. Retain the checkpoint, observation schema, environment count and evaluation seeds. ARiADNE uses a separate upstream policy and map set. Supplied maps are development data.

Warp 加速几何计算，PPO 使用 CPU 版 PyTorch。图策略从 18 个候选动作与扫描中选择。第二版输入协议屏蔽无效动作，仅用于框架。保存权重、观测协议、环境数量及评测种子。ARiADNE 使用独立的上游策略和地图集，随附地图属于开发数据。

## Small scenes and legacy demos · 小场景与历史演示

After office installation, run a short PX4 experiment with the command below. Library, depot and cafe use hash-checked OSRF assets. Small scenes use a sampled depth sensor and a different evaluator. The original Noetic demonstrations remain optional for port comparisons. They require a separate prefix and Catkin builds. Keep them outside the default office workflow.

办公室环境安装后可执行下方 PX4 短测。图书馆、仓库及咖啡馆使用经过哈希校验的 OSRF 资源。小场景使用抽样深度传感器和独立评测器。保留可选 Noetic 演示用于移植对照，需要独立环境和 Catkin 构建，不进入默认办公室流程。

```bash
.cpu/bin/python -m examples.run_sitl --agent Frontier --world two_rooms --steps 50 --out runs/small
```

Optional legacy comparison only · 仅用于可选历史对照

```bash
scripts/prepare_ros.sh noetic
scripts/build_paper.sh FUEL
scripts/build_paper.sh EPIC
for algorithm in TARE FAEP FALCON; do scripts/build_research.sh "$algorithm"; done
EXPLAB_ROS=1 scripts/office_missions.sh runs/noetic TARE
```

## Archived illustrations · 历史图示

The following plots describe earlier CPU and small-world trials with different stopping rules. They are independent of the current five-planner office check.

下图是采用不同终止规则的早期 CPU 和小场景试验，与当前五算法办公室测试分开解读。

![CPU geometry baselines · CPU 几何基线](exploration-comparison.png)
![Small-scene SITL experiments · 小场景仿真](sitl-overview.png)
