# Supermarket Sorting V3 项目交接文档

更新时间：2026-08-17

当前分支：`V3-single-item-handoff`

本文总结 V3 已完成任务、验证证据、当前问题和后续工作。

## 1. V3 当前结论

- 九类 YOLO 的数据采集、预标注、人工复核、去重、划分、训练、独立测试和 ROS 部署链路已经完成。
- 公开 MMK2 相机 FK、任务类别筛选和 RGB-D 三维定位已经完成。
- R1 随机目标搜索和五帧三维锁已在两个随机商品 seed 中通过。
- R1.5 已完成世界坐标快照、中距离观察点、odom 安全靠近、旧 base 锁失效和近场重锁，并在两个随机 seed 中通过。
- 独立底盘 Supervisor、激光门、命令 TTL 和退出零速已经接入。
- 当前右臂抓取代码可执行 `OPEN -> PREGRASP -> FEED -> CLOSE -> LIFT -> CARRY_RETRACT`。
- 最近一次动作虽然执行完，但公开相机显示可乐罐仍在货架，因此 `grasp_confirmed=false`。
- 持物运输、放货、放货确认和返回本轮真实起点尚未完成。
- 当前 V3 全量测试：100 项通过。
- 远端推送仍因 GitHub 权限不足而阻塞。

## 2. V3 阶段状态表

| V3 阶段 | 已完成 | 验证结果 | 未完成 |
| --- | --- | --- | --- |
| 九类 YOLO | 数据、训练、测试、权重、ROS 检测 | 数据泄漏审计 PASS；九类实时运行通过 | 极近距离域仍可能漏检 |
| 相机 FK | 公开模型相机链和动态关节输入 | 固定几何误差为 0 | 需持续覆盖更多姿态 |
| RGB-D 定位 | 任务筛选、深度过滤、三维变换 | 静态 100/100、多商品 30/30 帧通过 | 夹爪遮挡场景需加强 |
| R1 | 随机目标搜索和五帧锁 | seed 31、32 通过 | 阶段内有意禁止抓取 |
| R1.5 | 世界快照、中距离靠近、近场重锁 | seed 32、33 通过 | 近场锁后仍超出手臂范围 |
| Close lock | odom 锚定五帧近距离重锁 | manipulation admission 可生成 | 近距离检测稳定性仍需扩充 |
| 右臂抓取 | 完整动作状态机和安全保护 | 动作到 CARRY_RETRACT | 物件没有真实离架 |
| 配送闭环 | 尚未实现 | 未验证 | 运输、放货、返航全部待完成 |

## 3. V3 九类 YOLO 训练

YOLO 是 V3 的完整训练工程，不只是一个权重文件。

### 3.1 数据采集

- 从公开 `/head_camera/color/image_raw` 采集图像。
- 不读取 Server 内部商品坐标、bbox 或类别真值。
- 每个仿真随机 seed 使用独立目录，防止场景混淆。
- 采集工具支持保存间隔、JPEG 质量、自动续号、不覆盖和限量退出。
- 质量检查覆盖坏图、尺寸问题和重复度风险。
- 数据覆盖近/中/远距离、不同方向、画面边缘、遮挡和多商品同画面。

主要文件：

- `tools/capture_yolo_dataset.py`
- `tools/check_yolo_capture.py`
- `docs/yolo_dataset_collection.md`

### 3.2 预标注和人工复核

- `tools/prelabel_yolo_dataset.py` 支持批量预标注。
- 默认 batch 已按有限显存环境调低。
- 九类 class ID 顺序固定，并与模型 metadata 对照。
- 预标注必须人工复核 bbox、类别、误检和漏检。
- 无目标图使用空标签；缺少标签表示没有完成审核，后续工具会拒绝。
- 测试覆盖零检测、多类别、非法框、越界坐标和重复输出路径。

### 3.3 去重和归档

- `tools/archive_yolo_dataset.py` 负责类 ID 重映射、图片哈希去重和冲突标签检查。
- 原始合并数据有 151 张图片。
- 去除 2 张重复图后得到 149 张唯一图片。
- 总计 3491 个人工审核标注框。
- 九类均有标注。

类别：

```text
kele
sanmingzhi
heweidao
shupian
zhijin
maidong
kouxiangtang
pingguo
chengzi
```

### 3.4 数据集划分

`tools/split_yolo_dataset.py` 按场景而不是按单张图片划分，保证同一随机 seed 的连续帧不会跨 train/val/test。

| 子集 | 场景数 | 图片数 | 标注框数 |
| --- | ---: | ---: | ---: |
| train | 13 | 113 | 2650 |
| val | 2 | 18 | 425 |
| test | 2 | 18 | 416 |

泄漏审计：

```text
duplicate_image_across_splits = 0
scene_crossing_splits = 0
result = PASS
```

证据：`datasets/supermarket_9class_final/split_manifest.json`。

### 3.5 训练流程

训练命令：

```bash
./scripts/train_yolo.sh --data datasets/supermarket_9class_final.yaml --imgsz 640 --epochs 100 --batch 16 --device 0
```

- 使用与官方 Client 兼容的 Ultralytics YOLOv8。
- 训练前检查 train/val/test 是否有真实图片和检测框。
- 显存不足时依次降低 batch。
- 训练后分别运行 validation 和独立 test。
- 输出整体指标、逐类指标和混淆矩阵。
- 最佳 epoch：86。

本地训练报告：

```text
runs/detect/supermarket_9class_final/training_report.json
```

### 3.6 模型指标

验证集：

```text
precision = 0.98424
recall = 0.97831
mAP50 = 0.98446
mAP50-95 = 0.63420
```

独立测试集：

```text
precision = 0.96236
recall = 0.97503
mAP50 = 0.95823
mAP50-95 = 0.56474
```

逐类独立测试：

| 类别 | precision | recall | mAP50 | mAP50-95 |
| --- | ---: | ---: | ---: | ---: |
| kele | 0.9920 | 1.0000 | 0.9950 | 0.5958 |
| sanmingzhi | 0.9614 | 0.9500 | 0.9190 | 0.5902 |
| heweidao | 0.9897 | 0.9583 | 0.9653 | 0.5680 |
| shupian | 0.9904 | 0.9833 | 0.9863 | 0.6209 |
| zhijin | 0.8978 | 0.9677 | 0.9625 | 0.5661 |
| maidong | 0.9689 | 1.0000 | 0.9761 | 0.6829 |
| kouxiangtang | 0.9392 | 0.9600 | 0.9226 | 0.4119 |
| pingguo | 0.9505 | 0.9606 | 0.9248 | 0.5102 |
| chengzi | 0.9713 | 0.9952 | 0.9724 | 0.5367 |

### 3.7 最终权重交付

当前本地正式权重：

```text
file = weights/supermarket_9class_final.pt
size = 6243744 bytes
sha256 = c7fd58544b5e9c22be26e37897605cb1ce21e91bce93d8370878fb6d8f56c5c1
```

注意：

- `*.pt` 和 `runs/` 被 `.gitignore` 排除。
- 最终权重和完整训练报告不会自动随 Git 分支上传。
- 交接时必须单独复制权重，并用 SHA256 核对。
- 最终划分数据和 `split_manifest.json` 已进入 Git。

### 3.8 ROS 集成验证

- 类别名称从 checkpoint metadata 读取，不按硬编码 ID 猜类别。
- 60 秒运行约处理 1441 帧。
- 九类均有检测。
- invalid bbox 为 0。
- 任务目标为 `sanmingzhi` 时，1432 个选中帧，类别错配为 0。
- 任务切换时不复用旧检测。

证据：

- `diagnostics/yolo_9class_ros/runtime_report.json`
- `diagnostics/yolo_9class_ros/i2_runtime_report.json`
- `diagnostics/yolo_9class_ros/i2_integration_report.json`
- `diagnostics/yolo_9class_ros/multi_class_01.jpg`
- `diagnostics/yolo_9class_ros/public_rgb_01.jpg`

已知限制：

- 训练图主要是完整货架视角。
- 极近距离、严重裁剪、夹爪遮挡和尺度超出训练域时仍可能漏检。
- 后续应补采 close-range 数据，并建立独立 close-range test 场景。
- 不能只降低置信度来掩盖域偏移。

## 4. V3 公开相机 FK

相机 FK 来源于公开 MMK2 模型，不读取官方 Server 内部模型、隐藏 qpos 或相机真值。

公开相机链：

```text
base_link
  -> slide_joint
  -> head_yaw_joint
  -> head_pitch_joint
  -> camera mount
  -> head camera optical frame
```

动态输入只使用公开 `/joint_states`：

- `slide_joint`
- `head_yaw_joint`
- `head_pitch_joint`

缺失、重复、NaN 或 Inf 关节值都会拒绝，不自动填零。

验证结果：

- 本地最小模型与公开完整模型固定几何一致。
- 平移误差为 0。
- 旋转误差为 0。
- 零位姿和多组关节姿态测试通过。

关键文件：

- `models/mmk2_head_fk.xml`
- `perception/camera_transform_provider.py`
- `perception/camera_transform_node.py`
- `docs/mmk2_camera_fk_provenance.md`

## 5. V3 RGB-D 三维定位

定位输入：

- 任务类别检测 bbox。
- 头部 RGB。
- aligned depth。
- CameraInfo。
- 公开 joint states 计算的 `T_base_camera`。

安全检查：

- RGB、Depth、Joint 时间同步。
- CameraInfo 有效。
- 深度不是 0、NaN 或 Inf。
- 深度在传感器合理范围。
- bbox 中心 ROI 有足够有效深度比例。
- 使用中位数和 MAD 抑制离群点。
- 无有效深度时返回失败，不输出假原点。

运行验证：

- 静态场景 100 帧全部有效。
- 静态有效比例 1.0。
- 多商品场景 30/30 帧通过。
- 多商品验证检测到全部九类。

证据：

- `diagnostics/mvision_d2/static_summary.json`
- `diagnostics/mvision_d2/static_localization.csv`
- `diagnostics/mvision_d2/multi_product_summary.json`
- `diagnostics/mvision_d2/multi_product.jsonl`

## 6. V3 R1：随机目标搜索与五帧三维锁

状态机：

```text
WAIT_TASK
  -> SEARCH_TARGET
  -> TARGET_CANDIDATE
  -> TARGET_3D_VALIDATE
  -> TARGET_LOCKED
```

完成内容：

- 从 `/supermarket_sorting/task` 获取当前任务类别。
- 只接受精确类别匹配，不回退到其他商品。
- 首个观察位姿来自收到任务时的公开 odom。
- 没有检测时继续搜索，不复用上一帧目标。
- 五个唯一同步帧才形成稳定锁。
- 记录 bbox、置信度、RGB/Depth/Joint 时间戳、深度比例、`P_camera` 和 `P_base`。
- 使用位置标准差、连续跳变和离群点门。
- 锁定后持续发布零速。
- R1 节点没有手臂、夹爪、升降柱和配送 publisher。

运行验证：

- seed 31：`sanmingzhi` 锁定通过。
- seed 32：`sanmingzhi` 锁定通过。
- 两个 seed 的三维坐标明显不同，没有复用旧坐标。
- 非目标商品画面不生成假锁。
- 空画面会继续下一观察点。
- 当阶段 47 项测试通过。

结论：

```text
R1_RANDOM_TARGET_SEARCH = PASS
R1_TARGET_3D_LOCK = PASS
R1_GRASP_ALLOWED = false
R1_RANDOM_OBSTACLES_ALLOWED = false
```

证据：

- `diagnostics/R1_RANDOM_TARGET_SEARCH_REPORT.md`
- `diagnostics/r1_random_target_search_runtime.json`

## 7. V3 R1.5：世界快照、中距离靠近与近场重锁

完成内容：

- overview 锁从 base 坐标转换为 odom 世界坐标快照。
- 新增经激光和仿真验证的目标相对中距离观察点。
- 观察点根据当前随机目标位置计算，不使用固定商品坐标。
- 底盘通过 odom 低速导航靠近。
- 独立 Supervisor 是最终 `/cmd_vel` 发布者。
- 底盘移动后旧 `P_base_object` 明确失效。
- 到达观察点后重新做五帧 RGB-D 锁。
- 使用 `P_odom_object` 残差重关联同一目标。
- 目标丢失时先原地头部扫描，再选择安全观察点。
- 不在识别失败时盲目前进。

运行验证：

| seed | 任务类别 | 世界重关联残差 | 近场目标距离 | 结果 |
| ---: | --- | ---: | ---: | --- |
| 32 | sanmingzhi | 约 0.0240 m | 约 1.96 m | PASS |
| 33 | sanmingzhi | 约 0.0155 m | 约 2.03 m | PASS |

通过项：

- WORLD_TARGET_SNAPSHOT
- BASE_APPROACH
- OLD_BASE_LOCK_INVALIDATION
- NEAR_FIELD_SEARCH
- WORLD_TARGET_REASSOCIATION
- NEAR_FIELD_3D_LOCK
- BASE_COMMAND_SUPERVISOR
- NO_ARM_COMMAND_DURING_R1_5
- NO_GRIPPER_COMMAND_DURING_R1_5
- NO_SPINE_COMMAND_DURING_R1_5

两轮近场锁后目标仍超出手臂范围，因此没有提前执行抓取。

证据：

- `diagnostics/r1_5_final_validation.json`
- `diagnostics/r1_5_seed32_runtime.json`
- `diagnostics/r1_5_seed33_runtime.json`
- `diagnostics/r1_5_seed32_near_lock.png`
- `diagnostics/r1_5_seed33_near_lock.png`

## 8. V3 底盘安全与闪退修复

### 8.1 独立底盘监督

- `base_command_supervisor.py` 是最终速度节点。
- 上层只发布 `/baseline/cmd_vel_desired`。
- desired command TTL 为 0.25 秒。
- 命令过期立即归零。
- LaserScan 过期或无效时 fail-closed。
- 非有限速度命令被拒绝。
- 节点退出前连续发布零速。

激光阈值：

```text
front emergency stop = 0.55 m
front slowdown start = 1.20 m
side stop = 0.50 m
rear stop = 0.50 m
```

这些阈值没有为了跑通仿真而降低。

### 8.2 闪退根因

已确认的 R1.5 控制进程闪退根因：

- 同一 rclpy 日志调用点动态选择严重级别。

修复：

- 不在同一调用点动态切换 logger severity。
- 使用固定的 info/warning/error 调用点。
- 修复后 `PASS -> LASER_SLOW` 状态切换不再退出。

同时修复：

- 激光速度比例重复叠乘。
- 无目标超时开始时机错误。
- 退出后的非零速度残留风险。

### 8.3 GPU 和仿真窗口

- GUI 首次无法显示的原因是 X11 授权。
- 正确挂载 `/tmp/.X11-unix` 并执行最小 `xhost` 授权后可显示 RobotStudio。
- MESA iris 探测警告在当前验证中是非致命警告。
- GUI 占用显存较高时 YOLO 可回退 CPU。
- CPU 回退不等于 Server 闪退。

画面核验原则：

- 以用户可见 RobotStudio 和公开 ROS 相机 Topic 为准。
- 截图必须来自当前任务、当前时间和明确相机。
- 不用旧截图描述新状态。
- 不读取 Server 隐藏真值解释画面。

## 9. V3 Close Lock

`perception/anchored_rgbd_relock.py` 使用 R1.5 世界锚点约束近距离重新检测。

准入要求：

- task ID 与当前任务一致。
- 商品类别一致。
- 底盘静止。
- odom 和 joint state 新鲜。
- 五个唯一稳定帧。
- 深度合法。
- 新观测世界坐标与 R1.5 锚点匹配。
- 结果不是纯预测。
- `manipulation_allowed=true`。

工具：

```bash
python3 tools/capture_anchored_relock.py diagnostics/single_item_r15_lock.json diagnostics/single_item_close_lock_new.json diagnostics/single_item_close_lock_new.png
```

最近保留证据：

- `diagnostics/single_item_r15_lock.json`
- `diagnostics/single_item_close_lock_retry5.json`
- `diagnostics/single_item_close_lock_retry5.png`

## 10. V3 右臂抓取

主要文件：

- `common/right_arm_grasp.py`
- `tools/execute_single_grasp.py`
- `tests/test_right_arm_grasp.py`
- `tests/test_single_grasp_safety.py`

抓取几何：

- 使用 close lock 的 `P_base_close`。
- 所有 IK 在机械臂运动前完成。
- 包含 95 mm 指长工具中心修正。
- feed waypoint 必须单调接近。
- 不可达目标在执行前拒绝。

状态机：

```text
WAIT_INPUT
  -> OPEN
  -> PREGRASP
  -> FEED
  -> CLOSE
  -> LIFT
  -> CARRY_RETRACT
  -> HOLD_PENDING_VISUAL_VERIFICATION
```

执行保护：

- 底盘启动前必须持续静止。
- 抓取中检查底盘速度和 odom 位姿漂移。
- 任务变化立即中止。
- 中止时锁存实测手臂姿态。
- 不发布左臂命令。
- 不直接拥有最终 `/cmd_vel`。
- 轨迹完成不能自动确认抓取。

最近一次结果：

- 完成 OPEN。
- 完成 PREGRASP。
- 完成 FEED。
- 完成 CLOSE。
- 完成 LIFT。
- 完成 CARRY_RETRACT。
- 关节 FK 保持通过。
- 底盘静止通过。
- 公开头部和右腕图显示可乐罐仍在货架。

最终状态：

```text
vision_carry_verification = PENDING
grasp_confirmed = false
```

关键证据：

- `diagnostics/single_item_grasp_retry5_hold.json`
- `diagnostics/single_item_postlift_head.png`
- `diagnostics/single_item_postlift_right.png`

## 11. V3 关键文件索引

- `random_target_search.py`：R1/R1.5 主状态机。
- `base_command_supervisor.py`：最终速度 ROS 节点。
- `common/base_supervisor.py`：TTL、激光门和零速策略。
- `common/odom_navigation.py`：odom 低速控制。
- `common/r15_approach.py`：观察点、重关联和激光安全。
- `common/target_snapshot.py`：世界快照和旧锁失效。
- `perception/kele_detect.py`：九类任务筛选和 RGB-D。
- `perception/random_target_lock.py`：多帧稳定锁。
- `perception/anchored_rgbd_relock.py`：近距离世界锚定重锁。
- `common/right_arm_grasp.py`：右臂抓取规划。
- `tools/capture_anchored_relock.py`：close lock 工具。
- `tools/execute_single_grasp.py`：抓取执行工具。
- `tools/drive_base_to_odom.py`：odom 导航调试。
- `tools/rotate_base_to_yaw.py`：底盘转向调试。
- `tools/capture_ros_image.py`：公开 ROS 图像保存。

## 12. V3 安全约束

- 不读取官方 Server 内部源码、商品坐标、布局和碰撞真值做决策。
- `/cmd_vel` 只能由独立 Supervisor 最终发布。
- 命令或 Scan 过期/无效时必须输出零速。
- 不降低前向 0.55 m、侧向 0.50 m 激光硬停阈值。
- 底盘移动后不得复用旧 `P_base_object`。
- 所有世界重关联使用公开 odom 和传感器数据。
- close lock 必须匹配当前 task ID，并至少有五帧稳定观测。
- 未通过 close lock 不允许机械臂运动。
- 轨迹完成、夹爪闭合或 FK 正确不能单独证明抓取成功。
- 没有公开视觉随动证据时保持 `grasp_confirmed=false`。
- 返航目标必须是本轮开始时锁存的实测 odom，不能默认返回 `(0,0,0)`。

## 13. V3 测试

全量测试：

```bash
docker exec -w /workspace/baseline r1_client_seed31 python3 -m unittest discover -s tests -v
```

交接结果：

```text
Ran 100 tests in 0.077s
OK
```

主要覆盖：

- 九类模型名称读取。
- 任务类别筛选。
- RGB-D 深度和坐标变换。
- MMK2 相机 FK。
- 五帧目标锁。
- odom 世界快照。
- 中距离观察点。
- LaserScan fail-closed。
- Supervisor 命令 TTL。
- close lock。
- 右臂 IK 和轨迹。
- 抓取过程中底盘安全。
- 未经视觉确认不得把抓取标为成功。

## 14. V3 运行参考

ROS 环境：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=<与 Server 一致>
cd /workspace/baseline
```

当前会话使用过 Domain 101，README 示例使用 99；Server 和 Client 一致最重要。

启动底盘监督：

```bash
python3 base_command_supervisor.py
```

启动 R1/R1.5：

```bash
python3 random_target_search.py
```

只有同一 task ID、同一轮仿真续跑时才可使用 resume evidence。全新任务不得使用其他任务的旧证据。

执行抓取：

```bash
python3 tools/execute_single_grasp.py diagnostics/single_item_close_lock_new.json diagnostics/single_item_grasp_new.json
```

执行前必须确认：

- RobotStudio GUI 对用户可见。
- task ID 未变化。
- Supervisor 持续运行。
- 底盘为零速。
- close lock 仍新鲜。

执行后必须从公开头部/腕部相机核验物件是否真实离架。

## 15. V3 后续任务

### P0：修复真实夹持

1. 根据 close lock、头部图和腕部图测量商品相对两指的真实偏差。
2. 调整抓取方向、feed 终点或指间中心。
3. 不能通过伪造商品 XYZ 或降低安全门解决。
4. 每次重新运行都重新采集 task、RGB-D、odom、joint states 和完整 IK。
5. 抬升后同时检查原货位是否为空、商品是否靠近末端、是否连续随臂移动。
6. 只有组合证据通过才设置 `grasp_confirmed=true`。

### P1：持物运输

- 增加 carry 视觉验证。
- 保持安全 carry 姿态。
- 运输中持续检查夹爪反馈、物件位置和底盘安全。
- 证据丢失进入 UNCERTAIN/STOP，不能继续并声称成功。

### P2：放货

- 用公开 RGB-D、明确合法配置或人工确认获得放货区锚点。
- 跨多次 Server 重启复测锚点。
- 实现接近、放置、松爪、撤臂。
- 放货后确认目标位于放货区且机器人不再持物。

### P3：正确返航

- 任务开始、底盘未运动时锁存 `start_odom=(x,y,yaw)`。
- 放货确认后用 Supervisor 保护的 odom 导航返回。
- 同时检查位置误差和最终 yaw。
- 禁止使用地图原点、固定常量或上一轮起点。

### P4：完整随机闭环

- 先完成一个公开证据确认的单物件闭环。
- 再使用第二个随机商品 seed 验证不复用旧坐标。
- 最后接入随机障碍，验证“起点 -> 搜索 -> 抓取 -> 放货 -> 原起点”。
- 每轮保存 task ID、seed、起点 odom、目标锁、抓取确认、放货确认、返航误差和安全事件。

## 16. V3 Git 与交付状态

主要 V3 提交：

```text
80ad2d6 feat(perception): add randomized target search and 3d lock
ec04f11 feat(v3): add supervised near-field grasp pipeline
7f9424b chore(v3): prune redundant simulation diagnostics
```

当前交接分支：

```text
V3-single-item-handoff
```

Git 之外需要单独交付：

- `weights/supermarket_9class_final.pt`。
- `runs/detect/supermarket_9class_final/training_report.json`。

远端：

```text
origin = git@github.com:cyathea152-bit/supermarket_sorting_baseline.git
```

当前推送错误：

```text
Permission to cyathea152-bit/supermarket_sorting_baseline.git denied to jackeyM1.
```

获得 Write 权限后执行：

```bash
git push -u origin V3-single-item-handoff
```
