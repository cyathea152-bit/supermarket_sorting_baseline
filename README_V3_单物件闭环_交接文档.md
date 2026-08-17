# V3 单物件闭环交接文档

更新时间：2026-08-17

交接分支：`V3-single-item-handoff`

基础提交：`ec04f11 feat(v3): add supervised near-field grasp pipeline`

## 1. 当前结论

当前版本已经完成从随机任务目标识别、三维锁定、底盘安全靠近、近场重锁，到右臂执行预抓取、进给、闭合、抬升和回撤的代码链路与仿真验证。

但单物件闭环尚未完成。最近一次执行虽然到达 `CARRY_RETRACT`，公开相机画面仍显示可乐罐留在货架，未形成可靠夹持。因此证据保持：

```text
vision_carry_verification = PENDING
grasp_confirmed = false
```

运输到放货区、释放物件、视觉确认放货成功，以及返回本轮启动位置均未完成，不应对外宣称闭环通过。

## 2. 已完成内容

### R1：随机目标搜索与三维锁定

- 从 `/supermarket_sorting/task` 获取本轮目标类别，不使用 Server 场景真值。
- 使用正式九分类检测模型和头部 RGB-D 获取五帧稳定三维锁。
- 保存 `P_base_object`、`P_odom_object`、bbox、时间戳、稳定度和任务 ID。
- 目标、障碍物随机化时仍按当前传感器观测工作，不依赖固定物件坐标。

### R1.5：中距离观察与近场重锁

- 在 overview 锁后保存世界系目标快照。
- 使用 odom 导航到经激光/仿真验证的中距离观察点。
- 底盘移动后明确废弃旧 `P_base_object`，不能把移动前坐标交给机械臂。
- 重新进行 RGB-D 多帧锁定，并用 `P_odom_object` 做同一目标关联。
- seed 32、seed 33 的 R1.5 验证均通过，见 `diagnostics/r1_5_final_validation.json`。

### 底盘安全与闪退修复

- `base_command_supervisor.py` 是 `/cmd_vel` 的唯一最终发布者。
- 上层只发布 `/baseline/cmd_vel_desired`；命令超时、激光过期、非有限值或障碍门禁失败时监督器 fail-closed 输出零速。
- 保持前向硬停 `0.55 m`、侧向硬停 `0.50 m`，未为了跑通而降低阈值。
- 已修复 rclpy 同一调用点动态切换日志严重级别导致的控制进程退出。
- 退出路径会连续发布零速，避免控制节点结束后残留运动命令。

### 近距离抓取

- `perception/anchored_rgbd_relock.py` 实现基于 R1.5 世界锚点的五帧近距离 RGB-D 重锁。
- `common/right_arm_grasp.py` 实现右臂抓取几何和轨迹点规划，包含 95 mm 指长工具中心修正。
- `tools/execute_single_grasp.py` 实现：

```text
WAIT_INPUT -> OPEN -> PREGRASP -> FEED -> CLOSE -> LIFT
           -> CARRY_RETRACT -> HOLD_PENDING_VISUAL_VERIFICATION
```

- 抓取期间底盘必须静止；任务变化、底盘持续运动、姿态漂移或输入证据无效都会中止。
- 最近一次完整动作证据为 `diagnostics/single_item_grasp_retry5_hold.json`。

## 3. 尚未完成及下一步优先级

1. 修正末端进给/夹持几何，使夹爪真正包住物件，而不是只完成关节轨迹。
2. 在抬升与回撤后执行公开 RGB-D 随动验证：物件应离开原货架位置，并与末端预期位置一致；只有通过后才可设置 `grasp_confirmed=true`。
3. 抓取确认后规划到放货区的安全底盘路线；移动后继续使用 odom/传感器重定位，不能复用旧 `P_base`。
4. 实现放货动作、松爪、撤臂，以及公开相机确认物件已进入放货区。
5. 实现返航：任务启动时锁存实际 odom 起始位姿，完成放货后通过安全监督导航返回该位姿。不能把地图原点 `(0, 0, 0)` 或某次仿真的固定坐标当作起点。
6. 至少使用第二个随机种子完成一次完整“起点 -> 搜索 -> 抓取 -> 放货 -> 原起点”闭环验证。

## 4. 关键代码位置

- `random_target_search.py`：R1 与 R1.5 主状态机。
- `base_command_supervisor.py`：ROS 2 底盘最终命令监督节点。
- `common/base_supervisor.py`：速度 TTL、激光门禁及零速策略。
- `common/odom_navigation.py`：odom 路径跟踪逻辑。
- `common/r15_approach.py`：观察点选择和 R1.5 激光安全规则。
- `common/target_snapshot.py`：目标世界快照、坐标变换和旧锁失效。
- `perception/anchored_rgbd_relock.py`：锚定式近距离多帧重锁。
- `common/right_arm_grasp.py`：抓取几何和右臂轨迹规划。
- `tools/capture_anchored_relock.py`：生成近距离锁 JSON 与叠加图。
- `tools/execute_single_grasp.py`：执行单次预验证抓取并保存结果。
- `tools/drive_base_to_odom.py`、`tools/rotate_base_to_yaw.py`：受监督的 odom 调试工具。

## 5. 关键安全约束

- V2.1 只可参考控制接口、关节模型和已验证的传感器事实，不能复制其路线或场景坐标。
- 禁止读取 Server 内部场景真值决定目标位置或路线。
- 不得降低前向 `0.55 m`、侧向 `0.50 m` 激光硬停阈值。
- `/cmd_vel` 只能由独立监督器最终发布。
- 底盘移动后必须重新计算当前 `P_base_object`。
- close lock 必须满足当前任务 ID、五帧稳定、非预测结果、底盘静止和 `manipulation_allowed=true`。
- 机械臂动作完成不等于抓取成功；没有公开视觉证据时必须保持 `grasp_confirmed=false`。
- 返航目标必须是本轮任务启动时实测并锁存的 odom 位姿。

## 6. 测试

在当前 ROS 2 客户端容器中执行：

```bash
docker exec -w /workspace/baseline r1_client_seed31 \
  python3 -m unittest \
  tests.test_random_target_lock \
  tests.test_anchored_rgbd_relock \
  tests.test_base_supervisor \
  tests.test_odom_navigation \
  tests.test_r15_approach \
  tests.test_r15_node_safety \
  tests.test_right_arm_grasp \
  tests.test_single_grasp_safety \
  tests.test_target_snapshot
```

交接前结果：`Ran 60 tests ... OK`。

## 7. 运行参考

每个 ROS 终端先加载环境，并使用当前仿真的 domain ID：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=101
cd /workspace/baseline
```

先启动最终底盘监督器：

```bash
python3 base_command_supervisor.py
```

再启动随机搜索/R1.5 主节点。全新随机任务不要传入其他任务的旧证据：

```bash
python3 random_target_search.py
```

仅在同一 task ID、同一轮仿真续跑时才可使用：

```bash
python3 random_target_search.py \
  --resume-evidence diagnostics/r1_5_seed32_runtime.json
```

近距离重锁和抓取工具示例：

```bash
python3 tools/capture_anchored_relock.py \
  diagnostics/single_item_r15_lock.json \
  diagnostics/single_item_close_lock_new.json \
  diagnostics/single_item_close_lock_new.png

python3 tools/execute_single_grasp.py \
  diagnostics/single_item_close_lock_new.json \
  diagnostics/single_item_grasp_new.json
```

执行前必须确认 RobotStudio GUI 对用户可见、任务 ID 未变化、监督器持续存活、底盘为零速，并在动作后从公开头部/腕部相机核验真实结果。

## 8. 主要证据

- `diagnostics/r1_5_final_validation.json`：两个随机种子的 R1.5 汇总。
- `diagnostics/r1_5_seed32_runtime.json`、`diagnostics/r1_5_seed33_runtime.json`：运行细节。
- `diagnostics/r1_5_seed32_near_lock.png`、`diagnostics/r1_5_seed33_near_lock.png`：近场锁图。
- `diagnostics/single_item_close_lock_retry5.json`：最近一次抓取准入锁。
- `diagnostics/single_item_grasp_retry5_hold.json`：机械臂完整动作和保持证据。
- `diagnostics/single_item_postlift_head.png`、`diagnostics/single_item_postlift_right.png`：抬升后公开相机证据；用于判断物件没有随夹爪离架。

## 9. Git 状态说明

`ec04f11` 已在本地完整提交，包含 63 个代码、测试和诊断文件。此前向 `origin` 推送失败，因为本机 GitHub SSH 身份 `jackeyM1` 对 `cyathea152-bit/supermarket_sorting_baseline` 没有写权限。新交接分支仍需远端为该账号授予 Write 权限，或提供一个 `jackeyM1` 可写的目标仓库。
