# M1 官方基线与安全控制报告

日期：2026-08-07（Asia/Shanghai）

## 1. Git 状态、分支和提交

- 仓库：`/mnt/data/4/supermarket_sorting_baseline`
- 分支：`v2.1`
- M1 基线：`5e11f1706c7900da7369415a34ee0db21bddeda3`
- M1 开始时只有 `diagnostics/` 未跟踪，原跟踪文件无修改；M0 文档完整保留。
- 代码完成后的 HEAD（文档提交前）：`179fc34`。
- 未执行 `git reset --hard`，未删除镜像、权重或用户旧容器。

## 2. 当前新增提交列表

```text
179fc34 refactor: route baseline velocity through safety supervisor
28b5825 safety: add independent base command supervisor
110bbba test: add deterministic baseline safety tests
```

本报告及 M1 diagnostics 将由第四个提交 `docs: record official baseline and safety validation` 纳入。

## 3. 自定义 Server 的保存与停止记录

确认 `supermarket_sorting_server_route_m7` 的入口是仓库自定义 `scripts/run_cpu_validation_server.py` 后，保存了 inspect、logs、top、Topic、GPU 占用和启动参数，再执行 `docker stop --time 15 supermarket_sorting_server_route_m7`。容器未删除。

同时确认旧 Client `supermarket_sorting_client_m3` 运行旧九类验证代码且直接发布 `/cmd_vel`，保存状态后只停止该精确容器，未删除。原始证据见 `custom_server_*`、`custom_server_stop_record.txt`、`previous_client_*`。

本轮创建的官方 `supermarket_sorting_client` 与回归 Server `supermarket_sorting_server_m1_regression` 已在报告完成后按安全顺序停止；最终 `docker ps` 为空，停止后的用户旧容器仍保留。证据见 `m1_final_stop_record.txt`。

## 4. README 官方 Server 精确启动命令

README 固定环境命令如下。首次启动因 X11 未授权出现 `X11: Failed to open display :1` 与 `gladLoadGL error`；执行 README 前置命令 `xhost +local:docker` 后，官方入口成功启动，未修改 Server 源码。

```bash
docker run --rm -it \
  --gpus all \
  --network host \
  --ipc host \
  --name supermarket_sorting_server \
  -e DISPLAY=${DISPLAY} \
  -e ROS_DOMAIN_ID=99 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e MUJOCO_GL=glfw \
  -e SUPERMARKET_HEADLESS=0 \
  -e SUPERMARKET_ENABLE_RENDER=1 \
  -e SUPERMARKET_ENABLE_LIDAR=1 \
  -e SUPERMARKET_USE_GS=1 \
  -e TORCH_EXTENSIONS_DIR=/root/.cache/torch_extensions \
  -e SUPERMARKET_FIXED_BASELINE=1 \
  -e SUPERMARKET_RANDOMIZE=0 \
  -e SUPERMARKET_RANDOMIZE_OBSTACLES=0 \
  -e SUPERMARKET_TASKS=product_032 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v supermarket_sorting_cache:/root/.cache \
  supermarket_sorting:server \
  bash -lc "cd /workspace/supermarket_sorting_task && source /opt/ros/humble/setup.bash && python3 examples/supermarket_sorting/supermarket_sorting_server.py"
```

修改后回归重启时，旧 `--rm` 容器在 `docker stop` 返回后短暂保留名称；未强删容器，而以名称 `supermarket_sorting_server_m1_regression`、相同镜像/环境/挂载和同一官方入口启动唯一 Server。旧容器随后由 Docker 自动移除。

## 5. 官方 Server 和 Client 镜像 ID

- Server：`sha256:eb0b58a600b85910c2e5392852e9268ca6a5aaca02385ab8a0f69981d833c4b2`
- Client：`sha256:dbe0bfd2c75e34af430e2e79f07c0ab9528d843e6fc6b8ce067216fd28168f0e`

完整 inspect 与 digest 见 `official_server_image_inspect.json`、`official_client_image_inspect.json` 和 `m1_official_image_ids.txt`。

## 6. Docker GPU 与 PyTorch CUDA 结果

官方 Client 内结果：Driver 595.71.05，GPU 为 NVIDIA GeForce RTX 5060 Laptop GPU；PyTorch `2.7.1+cu128`，`torch.version.cuda=12.8`，`cuda_available=True`，设备数 1。1024×1024 CUDA 矩阵乘法及同步成功，结果形状 `(1024, 1024)`。审计 Shell 的设备不可见属于命名空间隔离，未改驱动。

## 7. ROS2 Topic 验证

官方 Client 环境为 `ROS_DOMAIN_ID=99`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。附件要求的任务、odom、scan、tf、joint_states、头部 RGB/深度与 camera_info、左右相机 Topic 均存在。

`/supermarket_sorting/task` 类型为 `std_msgs/msg/String`，publisher 为 `MMK2_mujoco_node`，QoS 为 transient local。实读 JSON 符合 schema 1，例如固定任务含一个 `kele` target。完整列表和消息见 `official_topic_list.txt`、`official_task_message.txt`。

## 8. 官方 scan、odom、图像实际频率

| Topic | 35 秒结果 | 最小间隔 | 最大间隔 | 标准差 |
|---|---:|---:|---:|---:|
| scan | 约 2.65 Hz | 约 0.297 s | 约 0.534 s | 约 0.082 s |
| odom | 约 24.00 Hz | 约 0.016 s | 约 0.067 s | 约 0.0033 s |
| joint_states | 约 24.00 Hz | 约 0.004 s | 约 0.079 s | 约 0.0042 s |
| RGB（rclpy 计数） | 23.718 Hz | 0.0011 s | 0.2099 s | 0.01992 s |

`ros2 topic hz` 对 RGB 在 35 秒窗口内未打印统计，但单帧 echo 和独立 rclpy 计数器均证明图像正常到达。预热复测 scan 为 92 帧/35.036 秒，即 2.626 Hz。

## 9. scan 低频问题结论

低频在 README 官方入口、GPU CUDA 实算正常、Server 预热后仍稳定复现，因此不是旧自定义入口造成，也不是“GPU 不可用”。现有证据最支持“官方镜像在当前 3DGS/渲染配置下的实际发布行为”；在不修改或插桩官方 Server 源码的约束下，无法进一步把时间拆分到渲染和传感器线程。报告保留实测值，没有伪造为文档期望频率。

## 10. 固定 Baseline 修改前运行结果

修改前按 README 执行 `./scripts/run_baseline.sh`：权重在 CUDA 加载，感知和控制节点正常，无 OOM 或 Python 异常。START、NAVIGATE、DETECT、ALIGN 通过；目标置信度约 0.933。CREEP 阶段持续请求 0.06 m/s，但接触货架后进展很小，未进入 CLOSE，因此 GRASP、LIFT、RETREAT、HOLD 未完成。结果是“固定抓取 Baseline 回归”，不是完整比赛任务。

## 11. 新测试框架结构

```text
pytest.ini
tests/
  conftest.py
  unit/
    test_task_message.py
    test_state_machine.py
    test_safety_limits.py
    test_kinematics_result.py
    test_cmd_vel_ownership.py
  integration/
    test_supervisor_independence.py
```

核心逻辑放在纯 Python `core/`，ROS 节点放在 `ros_nodes/`，未进行大规模目录重构。

## 12. 测试总数和结果

测试环境：官方 `supermarket_sorting:client`，Python 3.10.12，ROS2 Humble。

- `python3 -m pytest -q`：31 collected，31 passed，0 failed，0 skipped；
- `python3 -m pytest -q tests/unit`：29 passed；
- `python3 -m pytest -q tests/integration`：2 passed；
- `PYTHONPYCACHEPREFIX=/tmp/m1_pycache python3 -m compileall -q .`：通过；
- 所有新增 core 模块和 Supervisor 导入：通过。

每次 pytest 有 2 条 warning，唯一原因是 README 固定 Client 把仓库挂载为只读，pytest 无法创建 `.pytest_cache`；没有测试 skip。原始输出见 `m1_pytest_output.txt`、`m1_integration_output.txt`、`m1_compile_import_output.txt`。

## 13. 任务解析模块

`core/task_message.py` 提供冻结数据类 `TaskMessage`、`TaskTarget` 和 `parse_task_message(json_text)`。它验证 JSON、schema 1、非空 run_prefix、非负 count、目标数量、目标 id/kind、重复 id 和九种 kind；允许重复 kind，且不读取或要求 location_id/delivery_point，不从 id 推断位置。本轮解析结果未驱动固定控制器。

## 14. 最小状态机

`core/state_machine.py` 实现 IDLE、READY、RUNNING、RECOVERABLE_STOP、LATCHED_STOP、FINISHED 的白名单转移，非法转移抛出明确异常。历史记录 previous/current/reason/timestamp；RECOVERABLE_STOP 可恢复；LATCHED_STOP 只能在速度已为零时显式 reset 到 READY；FINISHED 不可回 RUNNING。

## 15. BaseCommandSupervisor 架构

```text
client_task_1.py（独立控制进程）
  -> TwistStamped /baseline/cmd_vel_desired
base_command_supervisor.py（独立 ROS2 进程、50 Hz timer）
  -> Twist /cmd_vel
官方 Server
```

Supervisor 使用 header.stamp 计算命令年龄，执行 TTL、速度/加速度限幅、非法数归零和停车状态处理。结构化 JSONL 由有界 queue 的独立 writer 线程写盘；安全 timer 只做非阻塞 `put_nowait`，不在终端逐周期打印。退出信号由节点在 ROS context 仍有效时处理，退出前连续发布零速度。

## 16. 所有 `/cmd_vel` 发布位置

源码 AST 静态测试和运行时 ROS 图均确认：只有 `ros_nodes/base_command_supervisor.py` 发布 Server `/cmd_vel`。`client_task_1.py` 只发布 `/baseline/cmd_vel_desired`。运行时两个 Topic 均各有一个预期 publisher/subscriber 链路；测试 `test_only_supervisor_publishes_server_cmd_vel` 防止绕过安全层。

## 17. TTL 和速度限幅参数

| 参数 | 默认值 | 来源 |
|---|---:|---|
| command_publish_hz | 50 Hz | 与原控制器循环一致 |
| command_ttl_sec | 0.25 s | 容纳正常调度抖动，远短于 3 秒 YOLO 阻塞 |
| max_linear_velocity | 0.45 m/s | 原固定 Baseline 最大线速度 |
| max_angular_velocity | 1.2 rad/s | 原固定 Baseline 最大角速度 |
| max_linear_acceleration | 0.8 m/s² | 原控制器线加速度斜坡 |
| max_angular_acceleration | 5.0 rad/s² | 原控制器角加速度斜坡 |
| zero_publish_count_on_shutdown | 5 | 50 Hz 下提供连续零速帧 |

配置位于 `config/base_command_supervisor.yaml`。README 固定 Client 为只读挂载，因此默认日志先写 `/tmp/m1_cmd_vel_trace.jsonl`，可通过 `SUPERMARKET_SUPERVISOR_LOG` 覆盖；本轮轨迹已复制回 diagnostics。

## 18. SAFE_STOP 语义

- 正常新鲜命令：RUNNING，速度和加速度受限；有效零命令按正常加速度策略趋零。
- 命令缺失/过期或非法：立即输出零，进入 RECOVERABLE_STOP；后续新鲜有效命令可恢复 RUNNING。
- 外部可恢复停车：`set_external_stop(reason)` 立即零速并记录原因，`clear_recoverable_stop()` 后回 READY 等待新命令。
- 危险锁定停车：`latch_danger_stop(reason)` 立即零速进入 LATCHED_STOP，忽略后续非零命令；速度已为零且显式 `reset_latched_stop()` 才能解除。

这些方法已作为后续避障/操作员层的接口预留，本轮没有加入 LaserScan 避障覆盖。

## 19. YOLO 阻塞安全验证

确定性集成测试让上层线程阻塞 3 秒，Supervisor timer 持续 tick，TTL 后至少产生 100 条超时零速记录。官方回归中又对精确控制器 PID 执行 `SIGSTOP`，当最后期望线速度仍为 0.45 m/s 时，`/cmd_vel` 实测为全零；最早超时年龄 0.260238 秒。恢复控制器后自动回 RUNNING。证据见 `m1_cmd_vel_during_controller_block.txt`、`m1_cmd_vel_trace.jsonl`、`m1_trace_analysis.txt`。

## 20. 运动学空解处理

`core/kinematics_result.py` 提供 `KinematicsResult` 和统一验证包装：None、空解、非数值、NaN/Inf、关节数量错误、超限均失败并给出 reason/diagnostics；调用者只能通过成功结果取得可发布位置。`client_task_1.py` 已接入真实升降加右臂七关节限位。

官方回归中实际观测到空解被拒绝、手臂保持，后续有效解完成抓取。由于未把有效运行姿态固定成独立确定性样例，“已知可达姿态单元回归”仍列为未完成，没有编造样例。

## 21. 固定 Baseline 修改后安全回归

修改后完整通过 START、NAVIGATE、DETECT、ALIGN/DEPLOY、GRASP/CLOSE、LIFT、RETREAT、HOLD/DONE，优于修改前停在 CREEP 的结果。Supervisor 转发正常，无速度震荡、无永久保持最后速度；3 秒上层阻塞后 TTL 归零并可恢复；上层退出和 Supervisor 退出均观测到连续零速。详见 `m1_fixed_baseline_safety_result.md`。

## 22. 修改文件

- 核心：`core/task_message.py`、`core/state_machine.py`、`core/safety_limits.py`、`core/kinematics_result.py`；
- ROS 安全层：`ros_nodes/base_command_supervisor.py`、`config/base_command_supervisor.yaml`；
- 迁移：`client_task_1.py`、`scripts/run_baseline.sh`；
- 清理健壮性：`perception/kele_detect.py`；
- 测试：`pytest.ini`、`tests/conftest.py`、5 个 unit 文件和 1 个 integration 文件；
- 文档与原始证据：`diagnostics/`。

固定路线常量、商品搜索策略和抓取动作序列没有重写。

## 23. 未执行项目

按本轮禁令，没有开发商品随机搜索、SemanticMap、ArUco 商品映射、Costmap、A*、随机障碍绕行、九类商品识别、九类抓取、配送平台或完整五订单状态机；没有修改官方 Server 源码，也没有驱动现有控制器执行任务 JSON。

## 24. 已知问题

1. 官方 scan 在当前 3DGS/渲染配置中只有约 2.65 Hz，明显低于文档预期；
2. `ros2 topic hz` 对高频 RGB 没有输出，只能用 rclpy 计数器验证；
3. 固定场景仍可能先产生空 IK 候选，现已安全拒绝并重试，但尚无固定的可达姿态单元样例；
4. 本轮没有 LaserScan 安全覆盖，Supervisor 只提供外部停车接口；
5. 固定 Client 的只读挂载导致 pytest cache warning，不影响测试结果；
6. 本回归只证明固定单商品抓取与基础底盘安全，不证明随机场景或配送能力。

## 25. 下一阶段前置条件

进入下一阶段前应保持 `/cmd_vel` 单一所有权和现有 31 项测试全通过；先定义 LaserScan 障碍停车策略、传感器 TTL、外部 stop 原因生命周期和仿真验收场景，再接入 Supervisor 预留接口。若后续开发地图或规划，应另开阶段，在不绕过 LATCHED_STOP/TTL 的前提下增加测试；本轮在此停止，不提前实现地图、规划、九类抓取或配送。
