# Supermarket Sorting 全项目任务交接文档

更新时间：2026-08-17

当前交接分支：`V3-single-item-handoff`

本文总结仓库从官方 Baseline、V1、v2.1 到 V3 的主要开发任务、YOLO 训练、仿真验证、失败结论和后续接续方式。必须区分“代码已实现”“动作链跑完”和“经公开传感器确认闭环成功”，三者不是同一件事。

## 1. 当前结论

- 当前继续开发基线是 `V3-single-item-handoff`，建立在 V3 上。
- V3 已完成九类 YOLO 数据采集、预标注、人工复核、去重归档、训练、独立测试和 ROS 部署。
- V3 已完成任务类别筛选、公开模型相机 FK、RGB-D 三维定位、随机目标搜索、世界快照、中距离靠近、近场重锁、独立底盘监督和右臂抓取动作链。
- 最近一次右臂动作到达 `CARRY_RETRACT`，但公开相机显示可乐罐仍在货架，因此必须保持 `grasp_confirmed=false`。
- 运输、放货、放货确认和返回本轮真实启动位姿尚未完成。
- v2.1 曾完成固定 Baseline 的命令/动作层 DONE 回归，并实现随机障碍导航、任务管理、语义地图、配送框架和抓取安全门；后来按更严格公开视觉标准验收时，没有确认真实持物与配送成功。
- v2.1 与 V3 是从 `main` 分出的平行路线。V3 不包含 v2.1 的全部代码，只能选择性借鉴。
- 当前 V3 全量测试：`100 tests ... OK`。
- 远端上传仍被权限阻止：`jackeyM1` 对目标 GitHub 仓库没有 Write 权限。

## 2. 分支关系

```text
main / V2: 5e11f17
├── V1: 07a4f6e
├── v2.1: 65b61fc
└── V3: ec04f11
    └── V3-single-item-handoff: 当前交接分支
```

- `V2` 没有独立提交，与 `main` 相同。
- `V1` 是第一次完整客户端探索。
- `v2.1` 是 M1～M4.6 的安全、导航、任务、语义地图、抓取和配送框架路线。
- `V3` 是九类 YOLO、随机目标三维锁、R1.5 靠近和当前单物件抓取路线。

## 3. 全阶段状态表

| 阶段 | 主要成果 | 验证状态 | 未完成 |
| --- | --- | --- | --- |
| 官方 Baseline / main | 固定路线、可乐检测、固定抓取 | 官方环境可运行 | 不支持随机闭环 |
| V1 | 完整客户端原型、导航、任务、语义地图、抓取、配送、九类权重 | 大量代码和测试 | 缺少分阶段正式报告 |
| v2.1 M1 | 独立 Supervisor、TTL、限速、IK 安全拒绝 | 31 项测试；固定动作链到 DONE | 未证明随机场景与配送 |
| v2.1 M2 | LaserScan、安全地图、A*、跟踪和重规划 | 72 项测试；随机障碍 5 seeds 到达 | 只有局部地图 |
| v2.1 M3 | TaskManager、九类商品库、Detection、SemanticMap | 99 项测试；可乐真实联调 | 未完成九类抓取配送 |
| v2.1 M4 | 货位映射、抓取/配送互锁、五槽模型、单件状态机 | 152 项测试；抓取 UNCERTAIN | 配送锚点未知 |
| v2.1 M4.5 | OpenCV ArUco、视觉持物证据、配送标定 | 176 项测试；识别 3 个标签 | 未覆盖 45 标签，抓取未确认 |
| v2.1 M4.6 | 抓取中心、完整轨迹 IK 门、位移保护 | retry9 后 230 项测试 | `kele_grasp_ready=false` |
| V3 YOLO | 九类数据、训练、测试和 ROS 部署 | 泄漏审计及实时九类验证通过 | 极近距离域仍可能漏检 |
| V3 RGB-D | 公开 MMK2 FK 和三维定位 | 100/100 静态、30/30 多商品帧通过 | 需扩大姿态覆盖 |
| V3 R1 | 随机目标搜索与五帧锁 | seed 31、32 通过 | 阶段内禁止抓取 |
| V3 R1.5 | 世界快照、中距离靠近、近场重锁 | seed 32、33 通过 | 目标仍超出手臂范围 |
| V3 当前抓取 | close lock、右臂动作、底盘静止保护 | 动作到 CARRY_RETRACT | 物件未真实夹起 |

## 4. 官方 Baseline、V2 与 V1

基础仓库提供官方 Server/Client Docker 环境、ROS 2 Humble 接口、CUDA 12.8、固定任务 Baseline、可乐单类检测、机械臂控制和固定路径。

`V2` 与 `main` 相同，基础提交为 `5e11f17`。

V1 提交 `07a4f6e Try1` 一次增加约 1.38 万行，建立了：

- `client_main.py` 和 `client/`：配置、任务、状态、目标选择、语义地图、巡检和协调。
- `navigation/`：代价地图、规划、控制、探索、恢复和优化。
- `manipulation/`：抓取、Profile、IK、几何和配送。
- 九类感知、ArUco、配送标定、CPU 验证和大量测试。
- `weights/retail_9class.pt` 九类权重。

V1 的价值是完整系统原型；不足是只有单个 Try1 提交，没有 v2.1/V3 的分阶段仿真报告。固定路线、配送坐标和历史运行结论不能直接用于当前随机场景。

## 5. v2.1 历史任务总结

v2.1 HEAD：`65b61fc`。历史报告可这样读取：

```bash
git show v2.1:diagnostics/m1_official_baseline_and_safety_report.md
git show v2.1:diagnostics/m2_laserscan_safety_navigation_report.md
git show v2.1:diagnostics/m3_task_semantic_map_report.md
git show 'v2.1:diagnostics/M4_商品抓取与单件配送闭环报告.md'
git show 'v2.1:diagnostics/M45_公开感知与闭环前置验证报告.md'
```

### 5.1 M1：官方环境、GPU 与独立安全层

- 核验官方镜像、ROS Topic、任务 JSON 和传感器频率。
- 官方 Client 实测 Driver `595.71.05`、PyTorch `2.7.1+cu128`、CUDA 可用。
- 独立 `BaseCommandSupervisor` 成为 `/cmd_vel` 唯一发布者。
- 上层只发布 `/baseline/cmd_vel_desired`，TTL 为 `0.25 s`。
- 增加限速、加速度、NaN/Inf、停车状态和 IK 空解拒绝。
- 上层阻塞 3 秒后 Supervisor 自动归零。
- 固定 Baseline 完成 `NAVIGATE -> DETECT -> DEPLOY/CREEP -> CLOSE -> LIFT -> RETREAT -> HOLD/DONE`。

验收：31 项测试通过。

### 5.2 M2：LaserScan 与随机障碍导航

- 六扇区 LaserScan、连续点簇过滤、无效 Scan fail-closed。
- Scan/odom/TF 新鲜度和多停车原因管理。
- 前向急停 `0.55 m`、减速起点 `1.20 m`、侧后方停止 `0.50 m`。
- 6 m × 6 m、0.10 m 分辨率滚动局部代价地图。
- 8 邻域 A*、PathFollower、阻塞/无进展检测和重规划。

验收：

- 72 项测试通过。
- 官方随机障碍 seed 1～5 全部到达公开导航目标。
- 未观察到碰撞，最小前距估算约 `0.597～0.598 m`。
- 固定单商品 Baseline 再次到达 DONE。

### 5.3 M3：任务理解和 SemanticMap

- TaskManager 管理多目标状态和失败恢复。
- 九类商品配置建立。
- 统一 Detection、bbox、置信度、时间戳和三维位姿校验。
- RGB-D 无有效深度时明确失败，不生成假坐标。
- SemanticMap 管理多个商品实例和 Marker 观测。
- 已知实例生成接近点并连接 M2 规划器。
- 未知搜索区域返回 `SEARCH_AREA_UNKNOWN`，不编造坐标。

验收：

- 99 项测试通过。
- 可乐检测置信度约 `0.9548`，4104 个深度样本形成三维位姿。
- 创建 `kele-0001`，搜索目标和 A* 规划成功。

### 5.4 M4：抓取、五槽配送和单件状态机

- ArUco 0～44 与五组货架、3 层 × 3 列货位映射。
- 商品与货位多帧关联和抓取准入。
- 九类抓取 Profile、空 IK 拒绝、抓取复核和底盘零速互锁。
- 机械臂 5 步小幅笛卡尔进给。
- 五槽配送模型与单件业务状态机。

验收：

- 152 项测试通过。
- 固定可乐完成检测、三维定位、空 IK 拒绝、重新检测、进给、闭合和抬升。
- 操作期间底盘为零速。

严格结论：抓取为 `UNCERTAIN`；没有证明商品随臂离架。配送平台锚点未知，返回 `DELIVERY_PLATFORM_POSE_UNKNOWN`，没有 false DONE。

### 5.5 M4.5：公开 ArUco、持物证据和配送标定

- 使用公开 RGB、CameraInfo、odom、joint states 和 FK 做 OpenCV ArUco。
- 增加标签像素、多帧、方差和新鲜度门。
- `VisualGraspEvidence` 检查离架、随臂抬升、靠近夹爪和运输期可见。
- 增加公开 RGB-D 配送平台人工 ROI 标定。
- 增加 LaserScan 六扇区诊断。

验收：

- 176 项测试通过。
- 安全导航到 7 个观察点。
- 连续识别标签 29、32、37，共 62 条稳定观测和 6 组图像/JSON。

严格结论：只覆盖 3/45 标签；没有真实抓取 CONFIRMED；配送锚点未跨多次重启复测。

### 5.6 M4.6：抓取几何和 retry6～retry9

- 标定 EE 到夹持中心偏移和有效夹持宽度。
- 每个 feed waypoint 保存 FK、中心误差和商品位移。
- CLOSE 前增加 `ALIGNED/MISALIGNED/UNCERTAIN` 门。
- 五点轨迹 IK 必须全部可达，并检查关节跳变和 FK 残差。
- 商品位移超过门限立即停止。

真实结果：

- retry6：到 `CARRY_CHECK`，`FAILED/LOST`。
- retry7：到 `CARRY_CHECK`，`FAILED/LOST`，商品被推离。
- retry8：第 4 个 fresh IK waypoint 不可达，`NOT_ADMITTED`。
- 离线证明底盘安全前移约 `0.06 m` 后，同一世界夹持中心可获得连续 IK；不是给商品坐标加 offset。
- retry9：新场景完成 fresh Detection、ArUco、RGB-D、SlotAssociation、底盘微调和轨迹 IK，获准到 PREGRASP。
- retry9 首个闭合前样本位姿变化 `0.061924 m`，超过 `0.025 m` 门，立即停止，未进入 CLOSE。
- retry9 后 230 项测试通过。

最终：`GraspVerification=UNCERTAIN`、`CarryMonitor=UNCERTAIN`、`kele_grasp_ready=false`，禁止进入配送。

### 5.7 v2.1 借鉴边界

建议迁移：

- 安全原因注册、传感器健康和恢复设计。
- 局部代价地图、A*、PathFollower 的接口与测试。
- TaskManager、SemanticMap 和配送槽模型。
- VisualGraspEvidence、配送验证和 false DONE 防护。
- 完整轨迹 IK 准入、位移门和安全回收。

禁止直接复制：

- 固定路线、历史坐标和旧配送标定。
- retry6～retry9 的商品坐标、手臂目标和 standoff。
- 会与 V3 Supervisor 冲突的旧 `/cmd_vel` 链。
- 未在当前场景用公开传感器重新验证的结果。

## 6. V3 九类 YOLO 训练与部署

YOLO 是当前分支的完整训练工程，不只是一个权重文件。

### 6.1 数据采集

- 从公开 `/head_camera/color/image_raw` 采集，不使用 Server bbox 真值。
- 每个仿真随机 seed 使用独立目录，避免跨场景污染。
- 支持采集间隔、JPEG 质量、续号、不覆盖旧图和 `--max-images`。
- 质量检查覆盖坏图、尺寸和重复度风险。
- 数据包含距离、方向、边缘位置、遮挡和多商品同画面。

文件：

- `tools/capture_yolo_dataset.py`
- `tools/check_yolo_capture.py`
- `docs/yolo_dataset_collection.md`

### 6.2 预标注与人工复核

- `tools/prelabel_yolo_dataset.py` 支持批量预标注和低显存安全默认值。
- 类 ID 固定对应九类商品，必须与模型 metadata 一致。
- 预标注不是最终真值，bbox、类别、漏标和误标必须人工复核。
- 无目标图写空标签；缺失标签表示未审核，后续工具拒绝。
- 测试覆盖零检测、多类别、格式、越界框和重复目标路径。

### 6.3 去重、归档和划分

- `tools/archive_yolo_dataset.py` 做类 ID 重映射、哈希去重和冲突标签检查。
- 来源 151 张图片，去除 2 张重复后为 149 张唯一图片。
- 总计 3491 个标注框，覆盖九类。
- `tools/split_yolo_dataset.py` 按场景划分，禁止同一 seed 跨集合。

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

### 6.4 训练流程

```bash
./scripts/train_yolo.sh --data datasets/supermarket_9class_final.yaml --imgsz 640 --epochs 100 --batch 16 --device 0
```

- 使用与 Client 兼容的 Ultralytics YOLOv8。
- 显存不足时降低 batch；预标注默认 batch 已做有限显存适配。
- 训练前检查 train/val/test 都有真实图片和标签。
- 训练后独立执行 val 和 test，输出逐类 precision、recall、mAP 与混淆矩阵。
- 最佳 epoch：86。
- 当前本地正式权重：`weights/supermarket_9class_final.pt`。
- 本地训练报告：`runs/detect/supermarket_9class_final/training_report.json`。

最终划分数据和 `split_manifest.json` 已进入 Git；`runs/` 和 `*.pt` 按 `.gitignore` 不进入 Git。也就是说，新克隆仓库不会自动获得最终九类权重，必须单独交付：

```text
file = weights/supermarket_9class_final.pt
size = 6243744 bytes
sha256 = c7fd58544b5e9c22be26e37897605cb1ce21e91bce93d8370878fb6d8f56c5c1
```

训练指标来自当前机器保留的本地 `training_report.json`。如果清理 `runs/`，应先把报告复制到可归档位置。

### 6.5 模型指标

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

| 类别 | 独立测试 mAP50 |
| --- | ---: |
| kele | 0.9950 |
| sanmingzhi | 0.9190 |
| heweidao | 0.9653 |
| shupian | 0.9863 |
| zhijin | 0.9625 |
| maidong | 0.9761 |
| kouxiangtang | 0.9226 |
| pingguo | 0.9248 |
| chengzi | 0.9724 |

### 6.6 ROS 集成

- 类别名称从 checkpoint metadata 读取。
- 60 秒约处理 1441 帧，九类都有检测，invalid bbox 为 0。
- 任务目标为 `sanmingzhi` 时，1432 个选中帧，类别错配为 0。
- 任务切换后不复用旧检测。

证据：

- `diagnostics/yolo_9class_ros/runtime_report.json`
- `diagnostics/yolo_9class_ros/i2_runtime_report.json`
- `diagnostics/yolo_9class_ros/i2_integration_report.json`

限制：训练图以完整货架为主，极近距离、严重裁剪和夹爪遮挡仍可能漏检。后续应补采 close-range 数据并建立独立测试场景，不能只降低置信度。

## 7. V3 公开相机 FK 与 RGB-D

- 相机链来自公开 MMK2 模型，不读取比赛 Server 内部模型。
- `T_base_camera` 只使用公开 joint states 的 slide、head yaw、head pitch。
- RGB、深度、CameraInfo 和关节状态均检查同步和新鲜度。
- bbox 中心区域使用稳健深度和 MAD 过滤。

验证：

- 静态定位 100/100 帧有效。
- 多商品 30/30 帧通过，并检测全部九类。
- 本地 FK 与公开模型固定几何误差为 0。

文件：

- `perception/camera_transform_provider.py`
- `perception/rgbd_localization.py`
- `docs/mmk2_camera_fk_provenance.md`
- `diagnostics/mvision_d2/`

## 8. V3 R1：随机目标搜索与三维锁

```text
WAIT_TASK -> SEARCH_TARGET -> TARGET_CANDIDATE
          -> TARGET_3D_VALIDATE -> TARGET_LOCKED
```

- 从任务 Topic 读取目标类别，只接受完全匹配类别。
- 首个观察点来自任务收到时的公开 odom。
- 五个唯一同步 RGB-D/FK 帧才形成锁。
- 保存 bbox、时间戳、深度比例、`P_camera` 和 `P_base`。
- 锁定后持续零速；没有手臂、夹爪、升降柱和配送 publisher。

验收：

- seed 31、32 均锁定随机场景中的 `sanmingzhi`。
- 非目标和空画面不生成假锁。
- 当阶段 47 项测试通过。
- `R1_RANDOM_TARGET_SEARCH=PASS`，`R1_GRASP_ALLOWED=false`。

证据：

- `diagnostics/R1_RANDOM_TARGET_SEARCH_REPORT.md`
- `diagnostics/r1_random_target_search_runtime.json`

## 9. V3 R1.5：世界快照、中距离靠近和近场重锁

- overview 锁转换成 odom 世界快照。
- 使用经激光/仿真验证的目标相对中距离观察点，不复制 v2.1 坐标。
- odom 导航由独立 Supervisor 控制最终速度。
- 底盘移动后废弃旧 `P_base_object`。
- 近场重新做五帧 RGB-D 锁，并按 odom 残差确认同一目标。
- 丢失目标时先头部扫描，再切换安全观察点。

验收：

- seed 32、33 均通过。
- 世界重关联残差约 `0.0240 m` 和 `0.0155 m`。
- 近场距离约 `1.96 m` 和 `2.03 m`，仍超出手臂范围，因此正确停止。
- R1.5 无手臂、夹爪和升降柱命令。

证据：

- `diagnostics/r1_5_final_validation.json`
- `diagnostics/r1_5_seed32_runtime.json`
- `diagnostics/r1_5_seed33_runtime.json`
- `diagnostics/r1_5_seed32_near_lock.png`
- `diagnostics/r1_5_seed33_near_lock.png`

## 10. 闪退、GPU 和仿真画面

- GUI 首次打不开的原因是 X11 授权；正确挂载 X socket 并执行最小 xhost 授权后可显示 RobotStudio。
- MESA iris 探测警告在已有运行中是非致命警告。
- GUI 占用显存较高时 YOLO 可回退 CPU，不能误判成 Server 闪退。
- R1.5 经常退出的代码根因是同一 rclpy 日志调用点动态选择严重级别；固定调用点后不再因状态切换退出。
- 激光速度比例重复叠乘和无目标超时已修复。
- 底盘节点退出前连续发布零速。

画面以用户可见 RobotStudio 和公开 ROS 相机 Topic 为准。截图必须对应当前任务、时间和相机，不能用旧截图描述新状态，也不能用 Server 隐藏真值解释差异。

## 11. 当前近距离重锁与抓取

- `perception/anchored_rgbd_relock.py`：世界锚定的近距离五帧重锁。
- `common/right_arm_grasp.py`：右臂几何、IK waypoint 和 95 mm 指长修正。
- `tools/execute_single_grasp.py`：底盘零速下执行预验证抓取。
- 检查 task ID、底盘速度、位姿漂移、关节反馈和完整 IK。
- 中止时锁存实测手臂姿态。

```text
WAIT_INPUT -> OPEN -> PREGRASP -> FEED -> CLOSE -> LIFT
           -> CARRY_RETRACT -> HOLD_PENDING_VISUAL_VERIFICATION
```

最近结果：

- 动作完成到 `CARRY_RETRACT`。
- 关节 FK 和底盘静止检查通过。
- 公开头部/右腕图像显示可乐罐仍在货架。
- `vision_carry_verification=PENDING`。
- `grasp_confirmed=false`。

证据：

- `diagnostics/single_item_r15_lock.json`
- `diagnostics/single_item_close_lock_retry5.json`
- `diagnostics/single_item_close_lock_retry5.png`
- `diagnostics/single_item_grasp_retry5_hold.json`
- `diagnostics/single_item_postlift_head.png`
- `diagnostics/single_item_postlift_right.png`

## 12. 当前 V3 关键代码

- `random_target_search.py`：R1/R1.5 主状态机。
- `base_command_supervisor.py`：最终 cmd_vel 节点。
- `common/base_supervisor.py`：TTL、激光门和零速策略。
- `common/odom_navigation.py`：odom 低速控制。
- `common/r15_approach.py`：观察点、重关联和安全。
- `common/target_snapshot.py`：世界快照和旧锁失效。
- `perception/kele_detect.py`：九类筛选和 RGB-D。
- `perception/random_target_lock.py`：多帧稳定锁。
- `perception/anchored_rgbd_relock.py`：近距离重锁。
- `common/right_arm_grasp.py`：右臂抓取规划。
- `tools/capture_anchored_relock.py`：生成 close lock。
- `tools/execute_single_grasp.py`：执行抓取并输出证据。

## 13. 安全约束

- 不读取 Server 内部源码、商品坐标、布局和碰撞真值做决策。
- v2.1 只借鉴接口和安全经验，不复制路线与场景坐标。
- `/cmd_vel` 只能由独立 Supervisor 最终发布。
- 命令或 Scan 过期/无效时 fail-closed 零速。
- 不降低前向 `0.55 m`、侧向 `0.50 m` 激光硬停。
- 底盘移动后不得复用旧 `P_base_object`。
- close lock 必须匹配当前 task ID、至少五帧稳定且允许操作。
- 轨迹完成、夹爪闭合或 FK 正确不能单独证明抓取成功。
- 没有公开视觉随动证据时保持 `grasp_confirmed=false`。
- 返航目标必须是本轮启动时锁存的实测 odom，不能默认 `(0,0,0)`。

## 14. 当前测试与运行

```bash
docker exec -w /workspace/baseline r1_client_seed31 python3 -m unittest discover -s tests -v
```

结果：

```text
Ran 100 tests in 0.077s
OK
```

ROS 环境：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=<与 Server 一致>
cd /workspace/baseline
```

当前会话使用过 Domain 101，README 默认示例为 99；两端一致最重要。

启动：

```bash
python3 base_command_supervisor.py
python3 random_target_search.py
```

只有同一 task ID、同一轮仿真续跑时才可使用 resume evidence。全新任务不得使用其他任务旧证据。

近距离工具：

```bash
python3 tools/capture_anchored_relock.py diagnostics/single_item_r15_lock.json diagnostics/single_item_close_lock_new.json diagnostics/single_item_close_lock_new.png

python3 tools/execute_single_grasp.py diagnostics/single_item_close_lock_new.json diagnostics/single_item_grasp_new.json
```

## 15. 后续优先级

### P0：真实夹持

1. 用 close lock、头部和腕部图确定物件相对两指偏差。
2. 调整抓取方向、进给终点或指间中心，不能伪造商品 XYZ。
3. 每次运行重新采集 task、RGB-D、odom、关节和完整 IK。
4. 抬升后同时验证原货位消失、物件接近末端和连续随臂运动。
5. 组合证据通过后才设置 `grasp_confirmed=true`。

### P1：运输与放货

- 迁移 v2.1 的 CarryMonitor/VisualGraspEvidence 设计。
- 运输证据丢失只能进入 UNCERTAIN/STOP。
- 用公开 RGB-D 或合法配置获得放货区锚点，并跨多次重启复测。
- 实现接近、放置、松爪、撤臂和放货后占用验证。

### P2：正确返航

- 任务开始且底盘未运动时锁存 `start_odom=(x,y,yaw)`。
- 放货确认后通过 Supervisor 保护的 odom 导航返回该位姿。
- 同时检查位置和最终 yaw。
- 禁止使用地图原点、常量或上一轮起点。

### P3：完整随机闭环

- 先完成一个公开证据确认的单物件闭环。
- 再用第二个随机商品 seed 验证不复用旧坐标。
- 最后接入随机障碍，验证“起点 -> 搜索 -> 抓取 -> 放货 -> 原起点”。

## 16. Git 状态

当前本地提交链：

```text
ec04f11 feat(v3): add supervised near-field grasp pipeline
d0811c3 docs(v3): add single-item pipeline handoff
7f9424b chore(v3): prune redundant simulation diagnostics
9d0a2e1 docs(v3): surface handoff document at repository root
```

远端：

```text
origin = git@github.com:cyathea152-bit/supermarket_sorting_baseline.git
```

推送阻塞：

```text
Permission to cyathea152-bit/supermarket_sorting_baseline.git denied to jackeyM1.
```

Git 之外仍需单独交付的关键产物：

- `weights/supermarket_9class_final.pt`：最终九类权重，SHA256 见 YOLO 训练章节。
- `runs/detect/supermarket_9class_final/training_report.json`：本地完整训练/测试报告。

授权后执行：

```bash
git push -u origin V3-single-item-handoff
```
