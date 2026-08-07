# 《M3任务理解与SemanticMap报告》

日期：2026-08-07
仓库：`/mnt/data/4/supermarket_sorting_baseline`
分支：`v2.1`

## 1. Git状态

M3 起始 HEAD 为 `91fa044daea5fa4c027267b4ebb07e3e38213a2e`，起始时除新建的 `diagnostics/m3_start_status.txt` 外无未提交代码。起始审计确认 M2 的 45 份诊断文件存在，官方 Client 基线为 `72 passed, 2 warnings`。

M3 代码拆分为四个中文提交：

1. `5213747 任务：新增任务管理与商品模型`
2. `e9794e0 感知：统一检测与物体位姿接口`
3. `902bd6d 建图：新增语义地图与商品实例跟踪`
4. `e5becae 导航：连接搜索目标与路径规划`

本报告、起始状态、最终测试和官方联调证据随第 5 个中文文档提交提交。提交后执行分支、HEAD、工作区和提交数量最终核验。

## 2. 测试数量

官方 Client 镜像中的最终全量结果为 `99 passed, 2 warnings in 6.69s`，即保留原 72 项并新增 27 项。两条 warning 仅因仓库以只读方式挂载、pytest 无法创建 `.pytest_cache`，不影响测试结果；Python 字节码已重定向到 `/tmp`。

新增测试覆盖任务状态、多目标与失败恢复、商品库、Detection 校验、无效/有效深度、ArUco 接口、SemanticMap 多实例关联、搜索目标、规划器连接以及 `/cmd_vel` 所有权。完整输出见 `m3_pytest_output.txt`。

## 3. TaskManager结构

`core/task/` 将任务拆为 `Task`、`Target` 和纯状态协调器 `TaskManager`：

```text
Task(task_id, targets, current_target, status)
  └─ Target(id, kind, quantity, status)
```

状态集合为 `WAITING → SEARCHING → FOUND → PICKING → DELIVERING → DONE`，失败进入 `FAILED`，并提供当前目标重试或跳转至下一等待目标的接口。TaskManager 接受已有的严格 `TaskMessage` 解析结果，不包含 ROS publisher、导航器或速度控制接口，也不从商品 ID 推断位置。

## 4. 商品数据库

`config/products.yaml` 包含 `kele`、`sanmingzhi`、`heweidao`、`shupian`、`zhijin`、`maidong`、`kouxiangtang`、`pingguo`、`chengzi` 九类商品。每类均提供 `id`、中文 `name`、`category`、`detection_class` 和 `grasp_profile`。

`grasp_profile` 本轮仅保留为接口；商品库没有 x/y/z、货架号或其他固定位置字段，未知商品会被显式拒绝。

## 5. Detection接口

`core/perception/Detection` 是 ROS 无关的冻结数据结构，字段为 `class_name`、`confidence`、`bbox`、`timestamp`、`camera_frame`、可选 `position_3d` 和 `source`。`BoundingBox` 要求有限、非负且具有正面积；置信度必须为 `[0, 1]` 内有限数；时间戳、坐标系和可选三维位姿均严格校验。

感知层只产生检测信息，不决定抓取、不选择导航目标，也不发布 `/cmd_vel`。官方联调脚本直接对真实 RGB 帧运行现有 `kele.pt`，获得 bbox `[394.5, 404.0, 447.5, 480.0]` 和置信度 `0.9548046588897705` 后构造标准 Detection，没有填造 bbox。

## 6. 深度定位

`ObjectPoseEstimator` 输入 Detection bbox、对齐深度图和 `CameraIntrinsics`，输出带明确成功状态和 reason 的 `PoseEstimateResult`。它过滤 NaN、Inf、零值、负值以及 `[0.05 m, 10.0 m]` 外深度；无有效样本时返回 `INVALID_DEPTH` 且 `pose=None`，不会产生假坐标。

有效深度采用 bbox 内有效样本中位数，置信度同时考虑检测置信度和有效深度比例。官方环境中一次真实检测使用了 4104 个有效深度样本，随后通过机器人实时里程计、关节状态和既有相机 FK 转换为 `world` 位姿。报告内的坐标仅为该次在线观测结果，不是商品配置或地图真值。

## 7. ArUco接口

`MarkerObservation` 仅包含 `marker_id`、`pose` 和 `timestamp`；抽象 `ArucoDetector.detect(image, timestamp)` 返回 marker observation 元组。接口不含 `product_kind`，也不将 marker ID（包括 32）解释成商品 ID。

正确的数据流为 `ArucoDetector → MarkerObservation → SemanticMap.update_marker`，Marker 与商品实例分别保存。

## 8. SemanticMap设计

`SemanticMap` 维护两类互不混淆的数据：

- `ObjectInstance`：商品实例集合；
- `MarkerObservation`：按 marker ID 保存的独立观测集合。

商品状态为 `UNKNOWN`、`VISIBLE`、`LOST`、`PICKED`。地图支持新增实例、更新检测、超时标记 LOST、标记 PICKED、按实例 ID 读取，以及按类别查询多个候选。没有三维位置的 Detection 返回 `POSITION_UNAVAILABLE`，不会进入地图。

## 9. ObjectInstance关联方法

关联同时要求类别一致、坐标系一致、实例未被 PICKED，且三维欧氏距离不超过默认 `0.35 m`。多个候选取最近者更新；同类检测若超出阈值则分配新的 `class-NNNN` 实例 ID，因此不会覆盖远距离旧实例。

查询结果可包含多个候选，排序优先 VISIBLE，再按置信度和最近观测时间排序；调用方不会得到写死的单一坐标。

## 10. SearchGoal生成

`SearchGoal` 包含 `target_instance`、`goal_pose` 和 `confidence`。已知候选根据机器人到实时观测物体的相对方向生成距离物体 `0.60 m` 的接近点；该距离是安全接近策略参数，不是货架或商品坐标。

当目标未知时，仅可使用显式配置的搜索区域；本轮没有全局地图，也未配置任何货架航点，因此返回 `success=false, reason=SEARCH_AREA_UNKNOWN`。系统不会编造搜索区域。

## 11. NavigationManager接口

`NavigationManager.plan_to_search_goal(goal, start_pose)` 只把 `SearchGoal.goal_pose` 转换为 M2 `PlanRequest(start, goal, timeout)`，再调用注入的 planner 和滚动局部代价地图。Planner 不接收或读取商品类别。

NavigationManager 没有 ROS node、publisher 或 `/cmd_vel` 字符串。后续运动仍保持 `Planner → PathFollower → BaseCommandSupervisor → /cmd_vel` 的 M2 安全链路。

## 12. 官方环境验证

验证使用未修改的官方镜像：Server image ID `sha256:eb0b58a600b85910c2e5392852e9268ca6a5aaca02385ab8a0f69981d833c4b2`，Client 为 `supermarket_sorting:client`。Server 保持 `SUPERMARKET_ENABLE_LIDAR=1`，固定任务 `product_032` 仅用于让现有单类 YOLO 稳定看到可乐；未读取 Server 源码、内部布局或障碍真值。

真实联调结果：

- 官方任务 `run_d4e03d0551e0` 进入 TaskManager，目标 `kele` 状态为 `SEARCHING`；
- YOLO 在 `cuda:0` 正常加载并产生置信度 `0.9548` 的真实检测；
- Detection 格式校验通过，4104 个深度样本产生三维位姿；
- SemanticMap 创建 `kele-0001`；
- SearchBehavior 返回 `KNOWN_CANDIDATES` 和相对接近点；
- NavigationManager 使用实时 LaserScan 更新的滚动代价地图调用 M2 A*，结果 `plan_success=true, reason=ok`；
- 运动阶段 `/cmd_vel` 恰有一个 publisher：`base_command_supervisor`；停止上层控制器后实测速度全零，Supervisor 记录 `RECOVERABLE_STOP / command_timeout`。

静态初始视野的检测数组为空时，流程等待真实商品进入视野，没有创建假实例或假坐标。完整机器可读结果与安全停止顺序见 `m3_official_runtime_evidence.txt`，复现实现在 `m3_official_validation.py`。

## 13. 修改文件

本轮代码与配置按模块新增或修改：

- 任务与商品：`core/task/`、`config/products.yaml`；
- 标准感知：`core/perception/`；
- 语义地图：`semantic_map/`；
- 搜索与导航连接：`navigation/search.py`、`navigation/navigation_manager.py`、`navigation/__init__.py`；
- 测试：7 个新增单元测试文件；
- 诊断与文档：`diagnostics/m3_start_status.txt`、最终测试输出、官方运行证据、官方联调脚本和本报告。

没有修改官方 Server、模型权重、M2 Supervisor/PathFollower/Planner 实现或旧容器。

## 14. 未完成内容

按 M3 边界，本轮明确未实现：

- 九类商品的完整检测权重与完整抓取动作；
- 五订单配送、收货点管理和端到端任务执行；
- 收益优化、复杂调度、强化学习或大模型决策；
- ArUco 与商品的业务绑定；
- 无全局地图情况下的预定义搜索区域；
- 完整抓取验收。

这些内容应在后续里程碑基于可靠地图、感知和操作接口继续实现。本轮到 M3 的任务理解、标准检测/位姿、SemanticMap、搜索目标和 M2 规划连接为止，不越过阶段边界。
