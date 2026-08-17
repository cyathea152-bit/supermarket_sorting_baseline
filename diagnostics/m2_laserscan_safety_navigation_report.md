# M2 LaserScan安全与随机障碍导航报告

日期：2026-08-07（Asia/Shanghai）

## 1. 结论

M2验收通过。M1原有31项测试与新增测试合计72项全部通过；`/cmd_vel`仍由独立的`BaseCommandSupervisor`唯一发布；LaserScan紧急停车、距离减速、Scan/odom/TF健康监测、多停车原因生命周期、滚动局部代价地图、A*、路径跟踪和重规划均已接入。官方随机障碍场景5个seed全部到达公开导航目标，没有观察到碰撞。M1固定单商品抓取再次完整通过`NAVIGATE → DETECT → DEPLOY/CREEP → CLOSE → LIFT → RETREAT → DONE`。

本轮没有修改官方Server源码，没有读取Server内部布局或障碍真值，也没有开发九类识别、ArUco映射、SemanticMap、商品搜索、抓取扩展、配送或五订单状态机。

## 2. Git基线与提交

- 分支：`v2.1`
- M2开始HEAD：`a0de920a60f9548ea2b2ec471b02150239766e97`
- M2代码HEAD（报告提交前）：`f065a27`
- M2提交：
  - `78de96e 安全：新增激光扫描与传感器健康监测`
  - `dd1376b 安全：接入障碍感知速度覆盖`
  - `3fcea24 导航：新增滚动局部代价地图与A星规划`
  - `f065a27 导航：新增路径跟踪与重规划`
  - 本报告和验收证据由第5个中文文档提交记录

执行前工作区只有已存在的`diagnostics/`未跟踪资料，不存在用户未提交代码被覆盖的风险。证据见`m2_start_git_status.txt`。

## 3. M1基线与最终测试

执行前在官方Client中运行原有测试：`31 passed, 2 warnings`。最终全量结果：`72 passed, 2 warnings in 6.48s`，新增41项测试；最终集成测试：`6 passed, 2 warnings in 6.27s`；compileall与关键模块导入均成功。两条warning仅因仓库按官方方式只读挂载，pytest不能创建`.pytest_cache`，没有skip或测试失败。

证据：`m2_preexisting_test_output.txt`、`m2_pytest_output.txt`、`m2_integration_output.txt`、`m2_compile_import_output.txt`。

## 4. Scan频率、TTL与安全距离

M1官方环境实测Scan约2.65 Hz，典型周期约0.38秒，观测最大间隔0.534秒。M2采用：

- `scan_timeout_sec=1.10`：约为最大实测间隔的2.06倍，容纳低频Scan与调度抖动，但没有放宽到数秒；
- `scan_recovery_frames=3`：连续3帧有效后才恢复；
- `odom_timeout_sec=0.30`、`tf_timeout_sec=0.30`；
- `sensor_startup_grace_sec=2.0`。

前向紧急距离按最坏速度估算：

```text
Scan间隔位移 = 0.45 m/s × 0.534 s = 0.240 m
制动距离     = 0.45² / (2 × 0.8)  = 0.127 m
固定安全余量 = 0.18 m
合计         = 0.547 m ≈ 0.55 m
```

因此配置`emergency_stop_distance=0.55 m`、`slowdown_start_distance=1.20 m`；侧向和后向停止距离均为0.50 m。最近一帧Scan只在1.10秒TTL内有效，越接近障碍前向速度比例越低。

## 5. LaserScan处理与区域

`core/scan_safety.py`划分`front_center`、`front_left`、`front_right`、`left_side`、`right_side`、`rear`六个区域。前向总角度60°，侧向角度50°，后向角度60°。

处理会拒绝NaN、Inf、0、负值、越过`range_min/range_max`的值、空ranges和非法角度元数据。每个扇区使用有效值第10百分位作为稳健距离，同时寻找阈值内连续点簇；至少3个连续点才构成障碍，避免单点噪声误停。有效点总数少于8时整帧无效并触发可恢复停车，而不是解释为无障碍。ROS2的`array.array` ranges已兼容。

向前时，0.55 m内连续障碍簇立即归零；0.55–1.20 m按距离线性减速。转向侧被占据时禁止向该侧继续转动，后退时0.50 m内后方障碍立即禁止反向运动。

## 6. 传感器健康与停车原因

`SensorHealthMonitor`使用单调时钟记录`last_scan_time`、`last_odom_time`、`last_tf_success_time`及有效状态。启动宽限后，Scan过期/无效、odom过期或TF不可用均形成独立可恢复停车原因；恢复时只清除对应原因，不影响其他原因。

`SafetyReasonRegistry`保存`reason/source/first_seen_time/last_seen_time/active/clear_condition/priority`。优先级为：危险锁定1000；前/后紧急障碍900/890；Scan无效/过期、odom/TF异常800–770；侧向障碍700；外部停车600；路径阻塞/无进展500/490；命令TTL 100。清除一个原因不会清除仍活跃的其他原因。

## 7. Supervisor修改与独立性

`ros_nodes/base_command_supervisor.py`订阅`/baseline/cmd_vel_desired`、Scan、odom与TF，并以独立进程50 Hz执行最终覆盖，仍是`/cmd_vel`唯一发布者。规划、YOLO或业务线程阻塞不影响安全timer；3秒规划阻塞集成测试中Supervisor继续运行，desired超过0.25秒后归零。启动和退出脚本先停止上层命令源，保留TTL归零窗口，最后停止Supervisor。

## 8. Costmap、规划器与PathFollower

`RollingLocalCostmap`不依赖`/map`或Server真值，只使用LaserScan和odom位姿。参数为0.10 m分辨率、6×6 m滚动窗口、机器人半径0.22 m、额外膨胀0.18 m、障碍TTL 2.0秒。包含原始障碍层、机器人外形加安全余量的膨胀层和临时阻塞层，地图变化递增`map_version`。

`AStarPlanner`在膨胀栅格上使用8邻域搜索，禁止对角穿角；检查起点、终点、空路径、无路径和0.20秒规划超时，并返回路径、失败原因、耗时、展开节点数和地图版本。

`PathFollower`只产生`/baseline/cmd_vel_desired`，使用0.35 m前视、0.22 m/s线速度、1.0 rad/s角速度上限和0.15 m到点容差。路径被新障碍覆盖、偏离超过0.50 m、8秒内进展不足0.05 m、连续2次路径阻塞或传感器失效时停车/请求重规划；重规划冷却为1.0秒。`START_OCCUPIED`等规划失败只停车等待地图更新，不进入永久锁定。

## 9. 官方随机障碍验收

官方Server入口保持不变，关键参数为：

```text
SUPERMARKET_FIXED_BASELINE=0
SUPERMARKET_RANDOMIZE=0
SUPERMARKET_RANDOMIZE_OBSTACLES=1
SUPERMARKET_TASKS=product_032
SUPERMARKET_ENABLE_LIDAR=1
ROS_DOMAIN_ID=99
```

公开目标为`(1.92, -1.50)`，来自本项目显式验收配置，不读取Server内部障碍坐标。起点约为`(1.92, -3.17)`，目标要求进入主通道并穿过随机障碍区；到点容差0.15 m。

| 输入seed | Server派生seed | 结果 | 首次到达耗时 | 最终odom (m) | 规划/重规划 | 紧急停车 | Scan无效记录 | 估算最小前距 | 碰撞 |
|---:|---:|---|---:|---|---|---:|---:|---:|---|
| 1 | 1000004 | 到达 | 70.3 s | (1.911, -1.599) | 启动占据等待后成功；旧日志未记录最终计数 | 0 | 0 | 约0.598 m | 未观察到 |
| 2 | 1000005 | 到达 | 107.0 s | (1.915, -1.605) | 54 / 14 | 0 | 0 | 约0.598 m | 未观察到 |
| 3 | 1000006 | 到达 | 71.6 s | (1.904, -1.636) | 1 / 0 | 0 | 11 | 约0.598 m | 未观察到 |
| 4 | 1000007 | 到达 | 72.5 s | (1.904, -1.636) | 1 / 0 | 0 | 8 | 约0.598 m | 未观察到 |
| 5 | 1000008 | 到达 | 99.4 s | (1.904, -1.636) | 1 / 0 | 0 | 1 | 约0.597 m | 未观察到 |

“Scan无效记录”来自Supervisor逐周期JSONL，均发生在启动/恢复窗口，没有形成`SCAN_STALE`停车；五轮传感器随后均稳定健康。Seed 2多次出现`START_OCCUPIED`，节点按规则保持零速等待地图更新并恢复，没有用高速脱困。其后将无进展阈值定为8秒、重规划冷却定为1秒，避免低频Scan下抖动。

当前JSONL没有直接写入每帧扇区距离；表中最小前距由运行中线性减速比例按`0.55 + scale × (1.20-0.55)`反推，是保守近似而非Server真值。碰撞结论来自运行观察、Server日志无碰撞事件、无紧急停车以及到达后的odom，不读取仿真内部接触真值。

每个seed的Server inspect/log、导航日志、Supervisor JSONL、最终odom和统计摘要均保存在`diagnostics/m2_*`。

## 10. M1固定抓取回归

随机导航完成后，使用官方固定Server、`product_032`和原`./scripts/run_baseline.sh`重新运行。流程完整到达`DONE`并记录`retreat done; task-one baseline complete with grasp retained`。Supervisor记录44,403条，最大线速度0.45 m/s，距离减速生效37,888次，紧急停车0次。贴近货架的CREEP因安全减速比M1更慢，但最终安全完成抓取和退出，没有危险回归。

证据：`m2_m1_fixed_baseline_regression.log`、`m2_m1_fixed_baseline_trace.jsonl`、`m2_m1_fixed_baseline_trace_summary.txt`及Server inspect/log。

## 11. 修改文件

M2代码共修改/新增24个文件、约2201行：

- 配置：`config/base_command_supervisor.yaml`、`config/m2_navigation.yaml`
- 安全核心：`core/safety_limits.py`、`core/safety_reasons.py`、`core/scan_safety.py`、`core/sensor_health.py`
- 导航：`navigation/{costmap,a_star,planner_types}.py`、`core/path_follower.py`
- ROS与启动：`ros_nodes/base_command_supervisor.py`、`ros_nodes/path_follower_node.py`、`scripts/run_m2_navigation.sh`
- 测试：新增/修改11个单元与集成测试文件
- 验收资料：本报告及全部`diagnostics/m2_*`证据

## 12. 已知风险与未完成项

1. 当前只有滚动局部地图，没有经公开资料校准的全局静态货架地图；未编造墙体/货架坐标。
2. Seed 2表明低频Scan和机器人自身附近点可能短时造成`START_OCCUPIED`；当前策略安全等待并恢复，但规划尝试数偏高。
3. 精确最小障碍距离没有作为独立字段写入JSONL，目前只能由减速比例估算；后续应直接记录各扇区稳健距离。
4. Seed 1使用到达后持续输出日志的早期版本，导致JSONL偏大；随后已修复为到达目标后自动退出，成功到达证据不受影响。
5. 当前5个seed是最低功能验收，不等同于10个以上seed的压力测试。
6. 固定抓取CREEP因距离减速明显变慢，功能仍通过；后续若优化必须保持0.55 m紧急覆盖，不能让抓取逻辑绕过Supervisor。
7. 本轮没有实现SemanticMap、九类识别/抓取、商品搜索、配送平台或完整比赛状态机。

## 13. 下一阶段前置条件

下一阶段必须保持72项测试、`/cmd_vel`单一所有权、0.25秒命令TTL和传感器可恢复停车。开始全局任务前，应先补充公开可审计的静态地图配置、直接记录扇区最小距离、扩大随机seed压力测试，并为`START_OCCUPIED`建立限频统计；任何业务、抓取或配送扩展仍不得绕过Supervisor。
