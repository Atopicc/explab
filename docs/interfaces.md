# Architecture and contracts · 架构与接口

## Office data flow · 办公室数据流

```text
Gazebo → sitl_loop → native_sitl → native_planner → ROS 2 C++
   ↑          ↑           ↑             ↓
  PX4 ← XRCE-DDS ← tracking ← waypoint / trajectory
                          ↘ recordings → offline verification
```

[Driver](../scripts/sitl_loop.py) uses private Gazebo transport and DDS domain 80 + instance. [Worker](../scripts/native_planner.py) uses Cyclone DDS on localhost, domain 90 + instance. Local pipes carry one timestamped JSON observation and one reply per sample. The [runner](../examples/native_sitl.py) checks clearance, sends measurements and tracks native commands. Never pass evaluator geometry to a planner. PX4 receives OffboardControlMode and TrajectorySetpoint through Micro XRCE-DDS. A local MAVLink heartbeat is separate. MAVROS is absent.

[驱动](../scripts/sitl_loop.py)使用独立 Gazebo 分区及 DDS 域 80 加实例号。[工作进程](../scripts/native_planner.py)仅在本机运行 Cyclone DDS，域为 90 加实例号。每次采样通过本机管道交换带时间戳的 JSON 观测和一条回复。[实验进程](../examples/native_sitl.py)检查净空、发送测量并跟踪原规划器指令。禁止将评测几何信息传入规划器。PX4 经 Micro XRCE-DDS 接收 OffboardControlMode 和 TrajectorySetpoint，本机另发 MAVLink 心跳，无需 MAVROS。

| Contract · 契约 | English | 中文 |
|---|---|---|
| Pose | ENU metres, FLU body, xyzw local-to-world unit quaternion, integer nanoseconds. Planner origin offset (30, 23, 0) m. | 世界系 ENU，机体系 FLU，位置单位米，局部到世界的单位四元数按 xyzw 排列，时间为整数纳秒。规划原点偏移 (30, 23, 0) 米。 |
| Clock | Gazebo elapsed time from the first airborne packet. About 5 Hz. Planners use ROS wall time. | 从首个空中数据包起计算仿真时间，约 5 Hz。规划器使用 ROS 墙钟。 |
| TARE / EPIC | Registered 360 × 32 lidar and odometry. TARE uses map and terrain, EPIC uses world. | 配准的 360 × 32 激光雷达和里程计。TARE 使用 map 及地形，EPIC 使用 world。 |
| FUEL / FAEP / FALCON | 160 × 120 depth in mm, fx = fy = 80, principal point (80, 60), 90° horizontal field. Optical pose, TransformStamped for FALCON. | 160 × 120 毫米深度，焦距 80 像素，主点 (80, 60)，水平视场 90°。提供光学位姿，FALCON 使用 TransformStamped。 |
| Output | TARE publishes /way_point. Others publish /planning/pos_cmd. Null means no fresh target. ENU velocity and yaw rate become PX4 NED commands. | TARE 发布 /way_point，其余发布 /planning/pos_cmd。空值表示无新目标。ENU 速度与偏航角速度转换为 PX4 NED 指令。 |
| Viewer | /explab/live markers and /explab/observed clouds. The display history clears traversed voxels. It has no feedback channel to the planners. | /explab/live 标记与 /explab/observed 点云。显示历史会清除后续射线穿过的体素。显示层不向规划器反馈。 |

## Recording · 记录格式

`manifest.json` describes the world, agent and tracker. `nodes.json` records loaded binaries and hashes. `profile.json` stores overrides and generated YAML records resolved parameters. `trajectory.csv` contains tick, stamp_ns, measured xyz, yaw, cumulative distance, seen voxels, target and applied command. Mission rows add covered_cells. `sensors.jsonl.gz` contains timestamps, pose, NED velocity, sampled rays and depths, then the full planner payload. A ninth field on depth missions holds guard lidar only. [Reader](../examples/native_report.py) must match timestamps and sample counts exactly. Preserve compatibility or version the packet reader and replay fixtures together.

上述清单记录世界、算法与跟踪器，节点文件含实际加载的二进制哈希，参数文件保存覆盖值，YAML 保存解析结果。轨迹表记录步号、纳秒时间、实测位置、偏航、累计距离、已见体素、目标及实际指令，任务模式增加覆盖单元数。压缩传感器文件依次含时间戳、位姿、NED 速度、抽样射线和深度、完整规划观测。深度任务第九项只供跟踪保护使用。[读取器](../examples/native_report.py)须严格核对时间与帧数。格式变更须兼容旧版或同步升级读取器与回放样例。

## Lightweight framework · 轻量框架

[Contracts](../shared/explab/__init__.py) use float32 scan origins and unit directions [R,3], ranges [R], boolean hit and valid masks. Misses carry maximum range. Drop invalid samples. VelocityCommand contains ENU m/s and rad/s. CPU simulation uses expanded boxes for collision and box or triangle ray intersections. The lightweight evaluator counts unique reachable free voxels in 3D. Office evaluation projects rays onto the floor. Keep the metrics separate.

[接口](../shared/explab/__init__.py)使用 float32 的射线起点与单位方向 [R,3]、距离 [R]、命中和有效布尔掩码。未命中返回最大量程，丢弃无效样本。VelocityCommand 使用 ENU 米每秒和弧度每秒。CPU 仿真用膨胀盒检测碰撞，用盒或三角形求交。轻量评测统计三维可达自由体素，办公室评测将射线投影到地面。两类指标须分开报告。
