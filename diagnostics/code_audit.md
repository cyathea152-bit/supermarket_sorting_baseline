# Baseline 代码架构审计

日期：2026-08-07（Asia/Shanghai）

## 项目目录结构

```text
.
├── README.md
├── client_task_1.py
├── common/
│   └── control.py
├── docker/client/
│   ├── Dockerfile
│   └── entrypoint.sh
├── kinematics/
│   ├── arm_kdl.py
│   ├── mmk2_fk.py
│   └── mmk2_kdl.py
├── models/
│   └── mmk2_head_fk.xml
├── perception/
│   ├── kele_detect.py
│   └── yolo_backend.py
├── scripts/
│   └── run_baseline.sh
└── weights/
    └── kele.pt
```

仓库没有 ROS package 元数据、launch 文件、配置目录、测试目录、任务管理包、导航包或配送包。

## 主入口和进程

主入口是 `scripts/run_baseline.sh`。它首先 source ROS2 Humble，在后台启动 `python3 -m perception.kele_detect`，然后在前台运行 `client_task_1.py`；EXIT trap 会停止感知进程。

本仓库定义两个 ROS2 节点：

1. `/kele_detect`（`KeleDetectNode`）：同步 RGB-D/YOLO 感知。
2. `/supermarket_sorting_task_one_client`（`TaskOneClient`）：固定路线导航和右臂抓取状态机。

两个进程都调用 `rclpy.spin(node)`，因此使用默认单线程 executor。没有显式 executor、callback group 或生命周期节点。

## Topic 订阅和发布关系

```text
Server odom ───────────────┬────────> KeleDetectNode
Server joint_states ───────┼────────> KeleDetectNode
Server RGB/depth/info ─────┘               │
                                           ├──> /kele/detections
                                           └──> /kele/result_image

Server odom ────────────────────────┐
Server joint_states ────────────────┼──> TaskOneClient
/kele/detections ───────────────────┘        │
                                            ├──> /cmd_vel
                                            ├──> /spine_forward_position_controller/commands
                                            ├──> /head_forward_position_controller/commands
                                            ├──> /left_arm_forward_position_controller/commands
                                            └──> /right_arm_forward_position_controller/commands
```

Baseline 不订阅 `/supermarket_sorting/task` 或 scan，因此会忽略任务列表，也无法规划绕开随机障碍物。

## 指定符号清单

以下指定组件均不存在：`TaskManager`、`MissionStateMachine`、`RobotCommander`、`SemanticMap`、`Costmap`、`AStar`、`PathFollower`、`GraspController`、`DeliveryController` 和 `SAFE_STOP`。

当前 `TaskOneClient.tick()` 是隐式任务状态机，包含 `NAV_SHELF`、`DEPLOY`、`CREEP`、`CLOSE`、`LIFT`、`RETREAT` 和 `DONE`。流程在保持抓取的情况下退回后停止，没有配送阶段。

## 直接发布 `/cmd_vel` 的位置

- Publisher 创建：`client_task_1.py:148`。
- 唯一实际 publish 调用：`client_task_1.py:309-317`，其中第 313 行发布 `/cmd_vel`。
- 速度请求来自 `follow_route()`（332-363 行）、抓取 creep（450-458 行）、退回（470-480 行）和各零速度分支。

代码没有集中式控制权/仲裁层，也没有在 shutdown 回调中发布最终零 Twist。正常 `DONE` 状态会在进程保持运行时持续发布零速度，但异常或进程被终止时没有代码级 SAFE_STOP 保证。

## ROS 回调时序和潜在阻塞点

- `perception/kele_detect.py:142-177`：`rgb_cb()` 在单线程 executor 中转换两幅完整图像，在第 152 行同步运行 YOLO 推理，随后执行 FK、坐标变换并发布可视化。推理期间，该节点的相机内参、深度、关节状态和里程计回调均需等待。
- RGB 与深度没有通过 `message_filters` 同步；回调直接使用最近保存的深度帧，因此即使没有正式阻塞，也可能存在时间偏差。
- `client_task_1.py:417-498`：50 Hz timer 在单个回调中完成导航、FK/IK、平滑、五次发布和日志。`arm_to()` 在 264-281 行同步调用 IK。显式 `target_height` 避免了 100 次随机高度搜索，但代码没有回调预算或超时监测。
- ROS 回调中没有 `sleep()`；所有 dwell 都通过 ROS 时钟判断实现，不会主动阻塞。
- 没有配置多线程 executor 或 callback group。感知与控制器位于不同 OS 进程，因此 YOLO 不会直接阻塞控制器回调，但会推迟检测消息。

## 固定坐标、商品和航点

`client_task_1.py:34-84` 固定了场景和操作参数：

- 黄线通道 Y = 2.475；
- 接近位置 X = 0.852；
- 路线点 `(1.92, 2.475)` 和 `(0.852, 2.475)`；
- 固定抓取朝向和右臂；
- 固定头部俯仰、升降柱高度、夹爪位置、部署偏移、creep 深度/速度、抬升量和退回阈值；
- 只接受中层货架的可达高度范围。

`perception/yolo_backend.py:10` 将唯一类别固定为 `kele`；`perception/kele_detect.py:52` 将默认权重固定为 `weights/kele.pt`。README 的固定 Server 示例指定 `product_032`。代码没有任务消息解析、商品分派、基于地图生成航点或配送位姿。

## 测试目录和现有测试数量

测试文件数量为 0，不存在 pytest、colcon 或 unittest 测试套件。详情见 `baseline_test_output.txt`。名为 `test()` 的运动学示例没有断言，并且 smoke 执行得到空右臂 IK 解。

## 当前使用 GPU 的模块

只有 `perception/yolo_backend.py` 导入 PyTorch 并选择 CUDA。它检查设备算力，在兼容时将 Ultralytics YOLO 放到 `cuda:0`；`auto` 模式不兼容时回退 CPU。主控制器和解析运动学使用 NumPy/SciPy/MuJoCo CPU 代码。外部官方 Server 镜像使用 GPU 渲染，但其源码不在本仓库中。

## 后续五块预计修改文件

以下仅为后续归属建议，本轮没有修改这些模块：

1. 任务与任务状态：新增 `task_manager.py` 和 `mission_state_machine.py`；将 `client_task_1.py` 缩减为组合入口并增加 `/supermarket_sorting/task` 解析。
2. 地图与规划：新增 `navigation/semantic_map.py`、`navigation/costmap.py` 和 `navigation/a_star.py`，消费 scan、TF 和 odom。
3. 命令执行与安全：新增 `robot_commander.py`、`navigation/path_follower.py` 和 `safety/safe_stop.py`，使其成为唯一 `/cmd_vel` 发布者，并增加看门狗和 shutdown 零速度。
4. 感知与抓取：后续调整 `perception/kele_detect.py`、`perception/yolo_backend.py`、`kinematics/*`，并新增 `manipulation/grasp_controller.py`，引入传感器同步和可测试的抓取阶段。
5. 配送与集成：新增 `delivery_controller.py`，接入任务状态机，更新 `scripts/run_baseline.sh`，并补充单元、集成和仿真测试。
