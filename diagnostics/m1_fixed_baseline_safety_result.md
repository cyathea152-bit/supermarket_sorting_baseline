# M1 固定 Baseline 修改后安全回归结果

日期：2026-08-07（Asia/Shanghai）

## 结论

修改后的固定抓取 Baseline 在官方固定 Server 中完整通过 `NAVIGATE → DETECT → ALIGN/DEPLOY → GRASP/CLOSE → LIFT → RETREAT → HOLD/DONE`，没有比修改前更早失败。该结论仅代表固定单商品抓取回归，不代表比赛完整任务通过。

## 环境与启动

- Server：官方镜像 `supermarket_sorting:server`，官方入口 `examples/supermarket_sorting/supermarket_sorting_server.py`，固定商品 `product_032`，关闭商品和障碍随机化。
- Client：官方镜像 `supermarket_sorting:client`，ROS2 Humble，仓库按 README 只读挂载。
- 启动：`./scripts/run_baseline.sh`，独立启动 Supervisor、感知和控制三个进程。
- Supervisor 轨迹：`diagnostics/m1_cmd_vel_trace.jsonl`。
- 完整 ROS 日志：`diagnostics/m1_fixed_baseline_safety.log`。

## 阶段结果

| 阶段 | 结果 | 证据摘要 |
|---|---|---|
| START | 通过 | Supervisor、YOLO 感知、固定控制器均正常启动；权重在 `cuda:0` 加载 |
| NAVIGATE | 通过 | 从初始位姿到达货架接近位姿 |
| DETECT | 通过 | kele 视觉目标锁定，样本数达到门限 |
| ALIGN | 通过 | 到达部署位姿并进入 creep |
| GRASP | 通过 | 进入 `close` 并闭合夹爪 |
| LIFT | 通过 | 进入 `lift`，升降关节完成抬升 |
| RETREAT | 通过 | 后退回通道，日志出现 `retreat done` |
| HOLD | 通过 | 进入 `done` 并保持抓取 |

首次视觉候选曾让底层 IK 返回空解。安全包装记录 `ik_returned_empty`、保持手臂且不发布空数组；后续视觉候选产生有效解后流程继续完成。这验证了运行时的空解拒绝路径，但尚未把该有效姿态固化为确定性的“已知可达姿态”单元样例。

## Supervisor 与 TTL 验证

运行时 `ros2 topic info -v` 显示：

- `/cmd_vel` 恰有一个 publisher：`base_command_supervisor`；
- `/baseline/cmd_vel_desired` 恰有一个 publisher：`supermarket_sorting_task_one_client`；
- Supervisor 是 desired Topic 的订阅者和 `/cmd_vel` 的唯一发布者。

在控制器请求 `linear.x=0.45` 时，对精确的 `client_task_1.py` PID 执行 3 秒阻塞。阻塞期间实测 `/cmd_vel` 为全零，Supervisor 持续记录 `RECOVERABLE_STOP / command_timeout`；控制器恢复发布后，状态自动回到 `RUNNING`。

轨迹统计：

- 记录 14,780 条；
- 最小超时命令年龄 0.260238 秒，符合 0.25 秒 TTL 加一个 50 Hz 周期；
- 193 条记录同时满足“上层最后期望线速度非零、Supervisor 输出严格为零、原因是超时”；
- 最大绝对输出线速度 0.45 m/s，最大绝对输出角速度 1.2 rad/s；
- 所有速度字段均为有限数；
- 阻塞恢复和启动恢复均观测到 `RECOVERABLE_STOP → RUNNING`。

## 停止验证

向精确控制器 PID 发送 `SIGTERM` 后，启动脚本先停止控制器和感知进程，保留 Supervisor 的 TTL 归零窗口，最后停止 Supervisor。退出窗口连续观测到多帧全零 `/cmd_vel`；Supervisor 自身退出前还连续发布配置的 5 次零速度。修复 ROS2 Humble 的重复 shutdown 后，短时清理回归没有 traceback，三个进程均退出。

## 未宣称内容

本回归没有开发或验证 SemanticMap、ArUco 商品映射、Costmap、A*、随机搜索、九类识别/抓取、配送平台或完整五订单任务。
