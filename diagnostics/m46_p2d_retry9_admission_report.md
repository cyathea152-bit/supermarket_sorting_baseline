# M4.6-P2d IK轨迹与retry9准入报告

## 结论

M4.6-P2d 离线运动学重构完成。retry9 在全新官方固定场景中通过 fresh Detection、OpenCV ArUco、SlotAssociation、RGB-D、完整连续轨迹 IK 和基座 standoff 调整，获准执行到 PREGRASP。

PREGRASP 首个闭合前证据样本观测到商品位姿变化 `0.061924 m`，超过 ObjectDisplacementGuard 的 `0.025 m` 门限，执行器立即以 `OBJECT_DISPLACED_DURING_FEED` 停止。没有进入 FEED、CLOSE、LIFT、RETREAT 或 CARRY_CHECK，没有生成 PREGRASP 人工批准文件，没有 retry10。

最终状态：`GraspVerification=UNCERTAIN`、`CarryMonitor=UNCERTAIN`、`kele_grasp_ready=false`，禁止进入 P3。

## 测试

- retry9 启动前：`230 passed in 7.18s`。
- retry9 安全停止后：`230 passed in 7.96s`，见 `diagnostics/m46_retry9_final_tests.txt`。
- 历史未跟踪文件 `diagnostics/m46_final_tests.txt` 未修改、未删除。

## retry8 五点完整离线 IK

| waypoint | forward offset | 状态 |
|---:|---:|---|
| 1 | `-0.150 m` | reachable |
| 2 | `-0.120 m` | reachable |
| 3 | `-0.090 m` | reachable |
| 4 | `-0.035 m` | unreachable / `ik_returned_none` |
| 5 | `0.000 m` | unreachable / `ik_returned_none` |

分类为 `B_STEP4_AND_FINAL_UNREACHABLE`。五类确定性 seed 均不能解出 step4/final；全合法 spine 扫描和小范围 orientation 扫描不能让 retry8 原底盘位姿下的 final 可达。

MultiSeed 使用 previous solution、当前关节、模型 midpoint、lower quartile、upper quartile，没有随机无限搜索。最佳离线方案是底盘沿自身前向 `0.06 m`、spine `0.30 m`、保留配置 tool orientation 和原五点直线轨迹；最小 joint margin `0.34`，最大相邻 joint delta `0.3345826789 rad`，世界商品夹持中心残差 `0.0 m`。没有修改 `0.0265 m` cylinder-center correction，也没有新增商品 XYZ offset。

详见 `diagnostics/m46_p2d_reachability_analysis.json` 和 `diagnostics/m46_p2d_ik_reachability_analysis.md`。

## retry9 运行身份

- Git HEAD：`1f61d8265ff3d1e9c09fe6272420e44969e3048b`。
- 官方任务 run prefix：`run_5bb21d7f6ea2`，目标 `kele`。
- Server container：`3087242d038c...`，image `sha256:eb0b58a600b8...`。
- Client container：`34eefdc85aa7...`，image `sha256:dbe0bfd2c75e...`。
- 固定参数：`FIXED_BASELINE=1`、`RANDOMIZE=0`、`RANDOMIZE_OBSTACLES=0`、`TASKS=product_032`、`ENABLE_LIDAR=1`。
- 未修改 Server 源码，未读取 Server 内部真值。
- 详细身份见 `diagnostics/m46_retry9_run_metadata.json`。

## fresh 公开感知与 standoff

导航全程由 `PathFollower -> /baseline/cmd_vel_desired -> BaseCommandSupervisor -> /cmd_vel` 执行。`/cmd_vel` 始终只有 Supervisor 一个 publisher；最终 publisher count 为 0。50 Hz 轨迹已无损压缩为 `diagnostics/m46_retry9_cmd_vel_trace.jsonl.gz`。

本轮实际公开发现并稳定验证 D 货架 ArUco，包括 `28、29、30、32`。近距 GS 画面出现标签斜视采样模糊，未降低 ArUco 阈值；安全头部细扫描找到 `pan=0.20 rad, tilt=-0.20 rad` 的 Detection/marker 共同有效视角。

standoff 调整前 fresh 结果：

- `kele -> ArUco 28 -> D_L1_C2`，8 帧稳定。
- 投影距离 `0.1828099 m`，时间偏差 `0.0 s`。
- 规划返回 `BASE_STANDOFF_ADJUSTMENT_REQUIRED`，请求前移 `0.08 m`。
- 预测五点全通，spine `0.18 m`，最大 joint delta `0.4036192 rad`，最小 margin `0.22`。

底盘通过 Supervisor/LaserScan 实际前移约 `0.0658 m`，没有超调；前方净距从约 `0.923 m` 变为约 `0.864 m`，始终高于 `0.55 m` 急停门。随后全部公开感知重新采集。

最终只读准入 `diagnostics/m46_retry9_live_grasp_ik_post_standoff.json`：

- `TrajectoryAdmission=PASS`。
- 五点 `[-0.150,-0.120,-0.090,-0.035,0.000] m` 全部可达。
- selected spine `0.16 m`，配置 orientation 不需要调整。
- 最小 joint margin `0.20`。
- 最大 joint delta `0.49752198 rad`，worst joint `6`，低于 `0.65 rad` 门。
- `all_waypoints_checked=true`、`final_grasp_center_preserved=true`、`command_publishers_created=0`。

## retry9 PREGRASP 结果

执行器运动前再次独立获取 fresh 数据并重新规划：`TrajectoryAdmission=PASS`，selected spine `0.32 m`，五点全通，最小 margin `0.36`，最大 joint delta `0.3313140 rad`，fresh 投影距离 `0.2144636 m`，时间偏差 `0.0 s`。

机械臂只执行 `OPEN -> PREGRASP`。PREGRASP 首个证据样本：

- 准入初始商品世界位置：`[0.9234661, 3.2346744, 0.9385898] m`。
- PREGRASP 观测商品世界位置：`[0.9241574, 3.2345852, 0.8766697] m`。
- 最大观测位移：`0.0619241 m`；门限：`0.025 m`。
- 结果：`OBJECT_DISPLACED_DURING_FEED / UNCERTAIN`。

该变化主要体现在公开 RGB-D 的垂直估计。无论属于真实位移、遮挡还是 PREGRASP 视角估计跳变，安全门都要求按 `DISPLACED/UNCERTAIN` 停止，不能批准 CLOSE。

- PREGRASP overlay/approval：未生成。
- FEED/CLOSE/LIFT/RETREAT/CARRY_CHECK：未运行。
- retry10：未启动。

完整证据见 `diagnostics/m46_grasp_runs/run_retry9/evidence.json` 和 `pregrasp.png`。

## 安全回收与最终状态

- 右臂六关节回到近零，spine 约 `0.00605 m`，夹爪约 `0.99721`（安全打开）。
- 右臂 command publisher count：0；`/cmd_vel` 最终 publisher count：0。
- retry9 Client/Server 均已停止并保留为 exited 容器。
- 安全回收证据：`diagnostics/m46_retry9_safe_arm_after_pregrasp_displacement.json`。

最终判定：`GraspVerification=UNCERTAIN`、`CarryMonitor=UNCERTAIN`、`kele_grasp_ready=false`、`P3 allowed=false`。本阶段在 retry9 停止；不得自动 retry10，不得进入 P3。
