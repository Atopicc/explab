# Contribution standards · 贡献规范

## Scope and review · 范围与审查

1. Reproduce the issue with a failing test, exact command, revision and observed stop reason. Keep generated captures local. Report the smallest useful numerical evidence.
   先给出失败测试、准确命令、代码版本和停止原因。生成的数据留在本地，提交可核验的最小数值证据。
2. Keep types and coordinate conversions in `shared/`, evaluation and simulation in `framework/`, strategies in `algorithms/` and process adapters in `scripts/`. Follow the [contracts](docs/interfaces.md). CPU imports must work without ROS, Torch, CUDA or Runtime.
   类型与坐标转换放在共享层，评测及仿真放在框架层，策略放在算法层，进程适配放在脚本层。遵循[接口契约](docs/interfaces.md)。CPU 导入不得依赖 ROS、Torch、CUDA 或 Runtime。
3. Pin upstream revisions and asset hashes. Document the source, license, transport changes, bug fixes and adaptations in the [register](integrations/README.md). Fail on unknown patch anchors. Build twice. Any change to scoring, search or stopping logic needs a named variant and a comparison against the pinned version.
   固定上游提交和资源哈希，在[来源清单](integrations/README.md)中记录来源、许可、通信改动、缺陷修复和适配。补丁定位失败须立即报错，并连续构建两次。评分、搜索或终止逻辑变更须单列变体并与锁定版本对照。
4. Keep truth geometry out of action selection. Document sensor filtering, calibration, auxiliary tracking sensors and initial free volume. Preserve failed attempts. Separate planner completion, stationary stop, interruption, time limit and full coverage.
   禁止使用真值几何选择动作。记录传感器过滤、标定、辅助跟踪传感器和初始自由空间。保留失败实验。分别报告规划器结束、停滞、中断、超时和完全覆盖。
5. Write new documents and updates in English and Simplified Chinese. Share commands, paths and data tables. Update [SOP](docs/SOP.md) in the same change as any operational change. Explain effects on existing recordings and parameter files.
   新增或更新文档须同时提供英语和简体中文，共用命令、路径和数据表。操作变更须同步更新[规程](docs/SOP.md)，并解释对已有记录及参数文件的影响。

## Verification before review · 提交前验证

```bash
.cpu/bin/python -m pytest -q
.cpu/bin/python scripts/check_release.py
git diff --check
```

Run Ruff formatting and lint checks on changed Python files. Use Bash strict mode, quote paths and propagate failures. Use C++17 with scoped locking, owned threads and explicit ROS clock types. For planner changes run the build, native checks and replay in SOP section 2. Include at least one closed-loop run per changed planner. Attach command, profile, stop reason, coverage, elapsed time, distance and known limitations. Include failure logs with personal paths and secrets removed.

改动的 Python 文件用 Ruff 格式化并检查。Bash 启用严格模式，路径加引号，向上传递错误。C++17 使用作用域锁、明确的线程所有权和 ROS 时钟类型。规划器改动须执行规程第 2 节的构建、原生检查及回放，每个变更算法至少进行一次闭环实验。附命令、配置、停止原因、覆盖率、耗时、距离及限制。失败日志需移除私人路径和敏感信息。
