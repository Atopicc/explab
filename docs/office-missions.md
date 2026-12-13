# Office measurements and failure analysis · 办公室评测与故障分析

[Run instructions · 操作步骤](SOP.md) · [Source register · 代码来源](../integrations/README.md) · [Data contracts · 数据接口](interfaces.md)

## What the recordings establish · 记录能证明什么

The earlier live demonstration used a common RViz history that only added endpoints. It accumulated outliers even when later beams traversed their locations. The planners never read that display cloud. The lidar packets themselves also contain off-wall returns. The display issue alone cannot explain a planner finish. To establish causation, compare native occupancy, frontier counts and stop transitions with and without preprocessing at the same recorded poses.

此前实时演示的 RViz 历史只添加端点。后来即使有光束穿过同一位置，离群点仍保留。规划器不读取这个显示点云。但激光数据包本身也包含偏离墙面的回波。单凭显示问题无法解释规划器提前结束。若要确定因果关系，需要在相同记录位姿下对比启用与关闭预处理时的原生占据地图、前沿数量及终止状态变化。

[Offline diagnostic · 离线诊断](../examples/office_diagnostics.py) samples every tenth lidar frame, excludes floor, ceiling, boundary and rotor regions, and checks horizontal distance to the 10 cm reference raster. The flagged threshold is 25 cm. Counts are returns, including repeats. Reference geometry is used only offline for this check.

每十帧抽取一帧，排除地板、天花板、场景边缘和旋翼区域。计算端点与 10 厘米参考栅格墙面的水平距离，以 25 厘米为异常阈值。按回波计数，包含重复点。此检查仅在离线阶段使用真值几何。

| Planner · 规划器 | Sampled · 抽样点 | Retained · 保留点 | Off-wall before · 过滤前偏离 | After · 过滤后偏离 |
|---|---:|---:|---:|---:|
| TARE | 486512 | 472833 | 2392 | 19 |
| EPIC | 129556 | 126858 | 1050 | 49 |

The [filter](../scripts/office_sensors.py) requires a neighboring azimuth in the same row within 0.10 m plus 4% of range. It wraps at 360°. This can remove valid narrow features. RViz separately clears cells crossed by later rays. The original live trials reported planner finishes at 190.0 s and 74.8 s. Neither covered the whole office. These counts do not establish a range-limit defect specific to TARE or EPIC.

[过滤器](../scripts/office_sensors.py)要求同一行至少一个相邻方位的距离差小于 0.10 米加当前量程的 4%，并处理 360° 接缝。细小实体也可能被过滤。RViz 另行清除后续射线穿过的栅格。原始实时实验分别在 190.0 秒和 74.8 秒报告算法结束，两次都未覆盖整个办公室。数据不足以证明 TARE 或 EPIC 在量程边界存在固有缺陷。

### FAEP

All 150 final command segments in the interrupted flight intersected the clearance-expanded map. This checks a straight segment from actual pose to command, not the global route. The queue held an old endpoint. A patch also left a manual unlock inside a scoped lock. The repair removes the extra unlock and restarts a divergent queue from odometry without changing the frontier objective. A repeat had 0 blocked segments in its final 150 commands but stopped stationary at 269.8 s with 14.38% coverage. Logs still showed trajectory start discrepancies and optimizer failures.

手动中断前最后 150 条实测位置至指令点的直线段均与膨胀后的地图相交。这一检查针对直线段，不能代表完整全局路线。队列持续输出旧终点，且兼容补丁在作用域锁内遗留了一次手动解锁。修复后移除重复解锁，队列偏离时从里程计重新规划，保留前沿目标函数。一次复验末尾 150 条指令均无阻挡，但仍在 269.8 秒停滞，覆盖率 14.38%。日志仍有轨迹起点偏差和优化失败。

### FALCON and EPIC · FALCON 与 EPIC

The FALCON recording first jumped at sample 746. Peak displacement was 3.84 m per sample. PX4 logged roll failure and propeller imbalance. Minimum recorded body height was +0.300 m. The runner then rejected a clearance violation. The later disconnect was secondary. There is no recorded negative body height or conclusive evidence of the initiating contact. A separate EPIC run also jumped near a wall. The runner now rejects steps over 0.8 m and asks the simulator to stop. FALCON uses depth braking, and both use a 0.68 m horizontal lidar guard. These tracking limits can increase stalls.

FALCON 在第 746 个采样点首次出现位姿突跳，最大单步位移为 3.84 米。PX4 报告滚转异常和螺旋桨失衡。记录的最低机体高度为正 0.300 米。随后实验进程因净空不足终止，后续断连是次生现象。没有记录到负高度，也无法确定最初接触的位置或原因。EPIC 另一次实验也在墙边突跳。现在单步超过 0.8 米会中止并通知模拟器退出。FALCON 启用深度制动，两者均使用 0.68 米水平激光保护距离。跟踪限制可能增加停滞。

## Evaluation · 评测定义

- Coverage counts the union of visible reachable 10 cm floor cells. Inflate obstacles by 25 cm on a 5 cm grid and flood-fill from launch. The reference office contains 197,881 reachable cells, including connected perimeter space. Coverage measures planar visibility. It does not measure map precision.
  覆盖率按可达区域内已见 10 厘米地面单元的并集计算。在 5 厘米网格上将障碍膨胀 25 厘米，再从起飞点连通填充。参考场景含 197,881 个可达单元，包括相连的外围区域。指标衡量平面可见性，不能衡量建图精度。
- Use near-horizontal measured rays sampled every 5 cm up to 8 m or the first return. Depth uses rows 54, 60 and 66. Lidar uses elevations within 0.08 rad of horizontal. The depth vehicle's additional tracking lidar contributes no planner data or coverage. The evaluator reads original packets independently of planner filtering.
  取近水平实测射线，以 5 厘米间隔采样到首个回波或 8 米。深度取第 54、60、66 行，激光取仰角绝对值小于 0.08 弧度的光束。深度机型的辅助跟踪雷达不参与规划和覆盖统计。评测独立读取原始数据包。
- Distance sums measured 3D displacements. Elapsed time comes from Gazebo. A finish indication must persist for 8 simulated seconds. Stationary means horizontal spans below 0.5 m on both axes over 150 samples. The normal cap is 18,000 commands. Only observing every reachable cell qualifies as full coverage.
  距离为实测三维位移之和，时间来自 Gazebo。算法完成信号必须持续 8 仿真秒。连续 150 帧的两个水平轴跨度均小于 0.5 米判为停滞。常规上限为 18,000 条指令。只有全部可达单元均已观测才算完全覆盖。

## Tuning · 参数选择

[Baseline · 基线](../config/baseline.json) retains launch defaults on the current port. [Office · 办公室](../config/office.json) overrides selected parameters. [Doorways · 门口实验](../config/doorways.json) additionally varies FAEP's trajectory-start cost, obstacle distance, optimization time and search budget. Use the [paired trial runner](../examples/tune_office.py) and the SOP to compare settings. These are candidates for this scene. No universal optimum is established.

基线沿用当前移植版启动默认值。办公室配置调整选定参数。门口实验另行调整 FAEP 的轨迹起点代价、障碍距离、优化时间和搜索预算。使用[配对实验程序](../examples/tune_office.py)及操作规程进行对照。这些配置是本场景的候选值，尚未证明全局最优。

| Planner · 算法 | Main controls | 调节重点 |
|---|---|---|
| TARE | Frontier size, added frontier points, look-ahead | 前沿大小、新增前沿点数、前瞻距离 |
| FUEL | A* time budget, cluster size, viewpoint clearance | A* 时间预算、聚类大小、视点净空 |
| FAEP | Inflation, path clearance, start cost and A* budget | 障碍膨胀、路径净空、起点代价与 A* 预算 |
| FALCON | Frontier size, occupied clearance, velocity | 前沿大小、占据区净空、速度 |
| EPIC | Cluster size, minimum radius and observation trust distance | 聚类大小、最小半径及观测可信距离 |

## Earlier ROS 2 reference · 早期 ROS 2 参考

The plot predates the current fixes. It records one stochastic run per planner. Different sensor fields of view and stop times preclude a controlled ranking. None reached 95%. 图为本次修复前每个规划器的一次随机实验。传感器视场和停止时间不同，不能据此作公平排名。五次均未达到 95%。

![Historical coverage and paths · 历史覆盖率及航迹](office-jazzy.png)

## Sixty-second check · 60 秒对照

The [trial log](office-trials.csv) records one headless flight per setting and algorithm, with a 300-command horizon. Every row reached the time limit. The five office-profile flights passed tracking replay on 1,505 packets with maximum timestamp skew of 8 ms. Fresh ROS 2 planner replays also returned at least 41 valid targets per 60 frames. The viewer history has no role in these tests.

[实验记录](office-trials.csv)中每个算法的每种设置各进行一次无窗口实验，上限为 300 条指令。所有实验均达到时间上限。办公室配置的五次实验通过了共 1,505 帧跟踪回放，最大时间偏差为 8 毫秒。重新启动的 ROS 2 规划器每 60 帧至少返回 41 条有效指令。这些测试不使用显示历史。

| Planner · 规划器 | Baseline % · 基线 | Office % · 办公室 | Office m · 办公室航程 | ROS error lines · 错误日志行数 |
|---|---:|---:|---:|---:|
| TARE | 11.93 | 11.06 | 20.47 | 0 |
| FUEL | 11.33 | 10.87 | 20.03 | 4 |
| FAEP | 7.53 | 9.48 | 15.94 | 12 |
| FALCON | 5.55 | 10.09 | 18.00 | 85 |
| EPIC | 13.73 | 14.61 | 21.27 | 0 |

The baseline scored higher for TARE and FUEL in this short pair. For the other three, the office profile scored higher. Solver randomness, concurrent workloads and field of view affect these observations. Retest serially with repeated trials and held-out scenes before selecting a default for a new deployment. FALCON logged 84 missed planning budgets. FAEP and FUEL reported search or yaw warnings at error level. The table includes these flights because their measurements and command playback passed verification.

这次短测中 TARE、FUEL 基线覆盖率较高，另外三种算法的办公室配置较高。求解随机性、并行负载和视场都会影响结果。新场景选参前应串行重复实验并使用留出场景。FALCON 的 84 条错误记录为规划超时。FAEP 和 FUEL 有搜索或偏航相关错误日志。由于测量和指令回放通过校验，表中保留这些记录。

![Office profile, 60 simulated seconds · 办公室配置，60 仿真秒](office-trials.png)

## Longer checks and timing trade-offs · 长测与时间预算

| Planner · 规划器 | Profile · 参数 | Limit s · 上限 | Observed % · 覆盖 | Path m · 航程 | Blocked last 150 · 末段阻挡 |
|---|---|---:|---:|---:|---:|
| TARE | office | 310 | 34.21 | 113.70 | 33 |
| FAEP | doorways | 280 | 16.38 | 69.30 | 0 |
| FALCON | office | 200 | 10.06 | 44.53 | 17 |
| EPIC | office | 200 | 18.44 | 66.23 | 54 |

All four reached the configured horizon. The final column checks the direct segment to a command against the padded reference model. It does not count collisions. FALCON and EPIC recorded no further jumps in these trials. The largest sampled steps were 0.091 m and 0.100 m respectively. FAEP moved beyond its previous stall, but other runs still produced trajectory errors. These trials have unequal durations and are diagnostic only.

四次均达到预设上限。末列检查实测位置至指令点的直线是否穿过膨胀后的参考模型，不代表碰撞次数。FALCON 和 EPIC 此次未再出现位姿突跳，最大单步位移分别为 0.091 和 0.100 米。FAEP 通过了此前的停滞区域，但其他实验仍出现轨迹误差。时长不同，仅用于诊断。

An additional [FALCON timing trial](../config/falcon-timing.json) increased the fast, normal and slow allowances to 0.32, 0.45 and 0.65 s. In 60 s it logged 2 overruns and covered 6.89%, compared with 84 overruns and 10.09% for the office candidate. The system load and routes differed. The timing profile remains optional.

[FALCON 时间预算试验](../config/falcon-timing.json)将快、中、慢预算调至 0.32、0.45 和 0.65 秒。60 秒内出现 2 次超时，覆盖 6.89%；办公室候选配置为 84 次超时、覆盖 10.09%。两次负载和路线不同，时间预算配置保留为可选项。

Tracking replay accepted the measured commands. The long FAEP and FALCON logs still contained 311 and 256 ROS error lines respectively, including failed searches and missed timing budgets. A recorded trajectory passing replay does not certify planner convergence.

实测指令通过了跟踪回放验证。FAEP 和 FALCON 长测日志仍分别有 311 和 256 行 ROS 错误，包括搜索失败与规划超时。航迹回放通过不能证明规划器收敛。
