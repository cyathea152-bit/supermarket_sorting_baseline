# Supermarket Sorting Task

## 运行环境版本

- CUDA：12.8
- PyTorch：2.7.1+cu128
- ROS2：Humble

本仓库是独立 Baseline。Server 运行仿真，Client 提供固定运行环境，Baseline 源码通过
挂载进入 Client。固定 Baseline 用于验证一次抓取流程。正式任务中，选手需要在规定时间内
尽可能多地完成商品抓取和放置。

## 部署

宿主机需要 Docker、NVIDIA Driver（Linux >= 570.26）、NVIDIA Container Toolkit 和
NVIDIA GPU。下载离线镜像包：

- [Server 镜像 tar]链接: https://pan.baidu.com/s/1w6qeDOqi0hcLstdCetfGvQ 提取码: dhti 
- [Client 镜像 tar]链接: https://pan.baidu.com/s/1oSuz6v0cloXq1Mg74gF0tQ 提取码: d64j 

下载完成后，在 tar 文件所在目录加载镜像：

```bash
docker load -i supermarket_sorting_server.tar
docker load -i supermarket_sorting_client.tar

docker tag \
  crpi-1pzq998p9m7w0auy.cn-hangzhou.personal.cr.aliyuncs.com/challengecup/supermarket_sorting_final:server \
  supermarket_sorting:server
docker tag \
  crpi-1pzq998p9m7w0auy.cn-hangzhou.personal.cr.aliyuncs.com/challengecup/supermarket_sorting_final:client \
  supermarket_sorting:client
```

```bash
xhost +local:docker
docker volume create supermarket_sorting_cache
```

## 固定 Baseline

启动固定 Server：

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

启动固定 Client，并挂载本仓库：

```bash
docker run --rm -dit \
  --gpus all \
  --network host \
  --ipc host \
  --name supermarket_sorting_client \
  -e ROS_DOMAIN_ID=99 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "$(pwd)":/workspace/baseline:ro \
  supermarket_sorting:client
```

在 Client 中启动 Baseline：

```bash
docker exec -it supermarket_sorting_client \
  bash -lc 'cd /workspace/baseline && ./scripts/run_baseline.sh'
```

## 正式运行

正式 Server 使用随机商品和随机障碍物：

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
  -e SUPERMARKET_RANDOMIZE=1 \
  -e SUPERMARKET_RANDOMIZE_OBSTACLES=1 \
  -e SUPERMARKET_SEED=11 \
  -e SUPERMARKET_TASKS=all \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v supermarket_sorting_cache:/root/.cache \
  supermarket_sorting:server \
  bash -lc "cd /workspace/supermarket_sorting_task && source /opt/ros/humble/setup.bash && python3 examples/supermarket_sorting/supermarket_sorting_server.py"
```

正式 Client 挂载选手 Baseline，启动后保持运行：

```bash
docker run -dit \
  --gpus all \
  --network host \
  --ipc host \
  --name supermarket_sorting_client \
  -e ROS_DOMAIN_ID=99 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /path/to/your_baseline:/workspace/baseline:rw \
  supermarket_sorting:client
```

选手程序通过 `docker exec` 在 Client 容器内启动。

替换权重：

```text
weights/kele.pt
```

也可以设置 `SUPERMARKET_BASELINE_WEIGHTS=/workspace/baseline/weights/custom.pt`。

## 任务指令

Server 每次启动会随机放置 45 个商品和通道内 5 个障碍物。障碍物保持箱体竖直，只随机
改变平面偏航角，并通过路径检查保证货架入口至配送台入口存在通路。

Baseline 固定航点不处理随机障碍物。正式程序应读取二维雷达并自行规划：

```text
/slamware_ros_sdk_server_node/scan
```

任务消息示例：

```json
{"schema_version":1,"run_prefix":"run_a1b2c3d4e5f6","count":2,"targets":[{"id":"item_run_a1b2c3d4e5f6_01","kind":"kele"},{"id":"item_run_a1b2c3d4e5f6_02","kind":"kele"}]}
```

查看当前任务：

```bash
ros2 topic echo --once /supermarket_sorting/task
```

## ROS2 话题

`ROS_DOMAIN_ID` 必须在 Server 和 Client 之间保持一致。

### Server 发布

| Topic | Type | 说明 |
| --- | --- | --- |
| `/slamware_ros_sdk_server_node/odom` | `nav_msgs/msg/Odometry` | 底盘位姿和速度 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 动态 TF |
| `/slamware_ros_sdk_server_node/scan` | `sensor_msgs/msg/LaserScan` | 二维激光雷达，默认 12 Hz |
| `/joint_states` | `sensor_msgs/msg/JointState` | 关节状态 |
| `/head_camera/color/image_raw` | `sensor_msgs/msg/Image` | 头部 RGB |
| `/head_camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | 头部 RGB 内参 |
| `/head_camera/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | 头部深度，毫米 |
| `/head_camera/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度内参 |
| `/left_camera/color/image_raw` | `sensor_msgs/msg/Image` | 左腕 RGB |
| `/left_camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | 左腕内参 |
| `/right_camera/color/image_raw` | `sensor_msgs/msg/Image` | 右腕 RGB |
| `/right_camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | 右腕内参 |
| `/supermarket_sorting/task` | `std_msgs/msg/String` | JSON 任务清单 |

### Server 订阅

| Topic | Type | 控制格式 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x`、`angular.z` |
| `/spine_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 升降柱 |
| `/head_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 头部关节 |
| `/left_arm_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 左臂 6 轴和夹爪 |
| `/right_arm_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 右臂 6 轴和夹爪 |

### Baseline 发布

| Topic | Type | 说明 |
| --- | --- | --- |
| `/kele/detections` | `vision_msgs/msg/Detection3DArray` | 可乐世界坐标检测结果 |
| `/kele/result_image` | `sensor_msgs/msg/Image` | 检测可视化图 |

`/joint_states` 顺序：

```text
slide_joint, head_yaw_joint, head_pitch_joint,
left_arm_joint1..left_arm_joint6, left_arm_eef_gripper_joint,
right_arm_joint1..right_arm_joint6, right_arm_eef_gripper_joint
```

## 参数说明

| 参数 | 推荐值 | 含义 |
| --- | --- | --- |
| `ROS_DOMAIN_ID` | `99` | Server 和 Client 通信域 |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | ROS2 RMW 实现 |
| `MUJOCO_GL` | `glfw` | 图形窗口；无头用 `egl` |
| `SUPERMARKET_HEADLESS` | `0` | 是否显示窗口 |
| `SUPERMARKET_ENABLE_RENDER` | `1` | 发布 RGB-D |
| `SUPERMARKET_ENABLE_LIDAR` | `1` | 发布雷达 |
| `SUPERMARKET_USE_GS` | `1` | 启用 3DGS |
| `SUPERMARKET_RANDOMIZE` | `1` | 随机商品位置 |
| `SUPERMARKET_SEED` | `11` | 商品随机种子 |
| `SUPERMARKET_RANDOMIZE_OBSTACLES` | `1` | 随机障碍物 |
| `SUPERMARKET_OBSTACLE_SEED` | 可选 | 障碍物随机种子 |
| `SUPERMARKET_TASKS` | `all` | 任务筛选 |
| `SUPERMARKET_BASELINE_WEIGHTS` | 可选 | 自定义权重路径 |

## 主要文件

```text
client_task_1.py             # 任务一控制程序
perception/kele_detect.py    # 可乐视觉检测
perception/yolo_backend.py   # YOLO 后端
kinematics/                  # MMK2 FK/IK
models/mmk2_head_fk.xml      # 相机 FK 模型
weights/kele.pt              # 默认权重
scripts/run_baseline.sh      # 启动脚本
```

## 项目交接说明（2026-08-17）

交接分支：`v2.1`

交接前提交：`bce9f931951a8e7bf3d1dc9c1ce965eea02ada62`

### 当前结论

仓库已经实现单件商品从搜索、预留、导航、抓取验证、运输、配送验证到 `DONE` 的软件状态机，并有自动化测试覆盖完整状态迁移。

当前没有完成真实机器人“抓取成功 → 持续持物 → 导航到配送台 → 放置 → 独立确认”的完整闭环。最后一次真实验收停止在 M4.6-P2f 的 STATIC 公开证据门：能获得 kele RGB-D 样本，但无法在同一静止窗口同步刷新 ArUco 28，因此结果保持 `OBSERVATION_UNCERTAIN`，没有执行 retry10、配送或 P3。

不要把以下记录解释为真实完整取送闭环：

- `f2e51ac` 的完整单件 `DONE` 是软件状态机测试；
- M2 固定 Baseline 到达 `DONE` 只完成抓取和退出，不包含配送放置；
- M4 固定 kele 动作链最终为 `UNCERTAIN`；
- M4.6 retry6/retry7 的真实抓取均为 `FAILED/LOST`，安全门正确阻止了配送。

### 已完成工作

- 导航：LaserScan 安全监控、局部代价地图、A*、路径跟踪、重规划和速度监督。
- 感知：kele YOLO 检测、RGB-D 三维定位、OpenCV ArUco 检测、货位关联和多帧公开证据。
- 操作：多种子 IK、完整接近轨迹检查、抓取前几何复核、运动互锁、夹持与持物验证。
- 配送：五槽平台模型、槽位预留、放置前后占用变化与实例一致性验证。
- 任务：单件取送状态机及 `FAILED/UNCERTAIN` 安全分支。
- 安全：`/cmd_vel` 统一经过 `BaseCommandSupervisor`；证据不足不会产生 false `DONE`。

关键提交：

- `f2e51ac`：集成单件取送闭环状态机；
- `6f2bec7`：记录 M4 抓取与配送验证结论；
- `ed666ad`：提交 P2 抓取证据门与失败检查点；
- `1f61d82`：增加 PREGRASP 人工批准与新鲜几何匹配门；
- `a1ea56c`：增加 PREGRASP 多帧相对货位位移判定；
- `07ef6b7`：提交 P2f 实时证据链静态门禁。

### 验证状态

仓库内最近一次完整自动化测试记录为：

```text
248 passed in 8.33s
```

证据文件：`diagnostics/m46_p2f_tests.txt`。

本次交接在宿主机尝试使用以下命令复测：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider
```

宿主机返回 `No module named pytest`，因此本次没有生成新的测试通过结论。应在官方 Client 容器或安装了项目测试依赖的环境中重新执行。

真实阶段准入状态：

```text
retry10_allowed              = false
P3_allowed                   = false
fixed_kele_closed_loop_ready = false
delivery_anchor_ready        = false
nine_class_perception_ready  = false
nine_class_grasp_ready       = false
```

### 主要阻塞项

1. 静止观察窗口无法同时获得新鲜 kele RGB-D 与 ArUco 28，缺少合格的 `T_marker_object` 联合样本。
2. kele 真实抓取尚未形成 `GraspVerification.CONFIRMED` 和持续 `CarryMonitor.HELD` 证据。
3. 配送平台没有经过合法公开来源和复测确认的世界坐标锚点。
4. 仓库只有 `weights/kele.pt`；其余八类没有可审计模型和逐类真实验证。
5. 随机商品、随机障碍和完整五单任务尚未达到准入条件。

### 建议接手顺序

1. 在固定干净场景复现 P2f STATIC，调整公开视角，使 kele 与 ArUco 28 在同一窗口持续可见。
2. 获得至少 10 个通过质量门、时间同步且 marker 每帧刷新的联合样本，再评估 slot-relative 噪声。
3. 只有 STATIC、spine 和安全机械臂观察门全部通过后，才允许 retry10；不要绕过 `OBSERVATION_UNCERTAIN`。
4. 真实抓取确认并持续持物后，再通过公开参数、显式配置或公开传感器标定配送平台锚点。
5. 固定单件完整闭环确认后，依次运行随机商品位置、随机障碍多 seed 和其他商品类别验证。

### 重点文件

- `mission/single_item.py`：单件任务状态机；
- `manipulation/`：抓取、IK、互锁和证据验证；
- `delivery/`：配送平台、预留和放置验证；
- `perception/`：kele 与 ArUco 实时感知；
- `diagnostics/M4_商品抓取与单件配送闭环报告.md`：M4 总结；
- `diagnostics/m46_p2_stop_report.md`：retry6/retry7 失败和安全停止；
- `diagnostics/m46_p2f_realtime_evidence_report.md`：当前最新真实阻塞结论。

### 本次清理

- 删除了 26 个零字节、未被报告引用的空诊断日志；
- 删除了当前账号有权限移除的 Python 字节码缓存；
- 保留约 102 MB 的非空诊断证据和约 22 MB 的 kele 模型权重；这些文件不是普通缓存，并支撑现有验证结论；
- 部分由容器用户 `nobody` 生成的 `__pycache__` 和 `.pytest_cache` 因目录权限无法物理删除，但已被 `.gitignore` 排除，不会提交或推送。

### 交接原则

继续保持现有安全语义：只有独立证据为 `CONFIRMED` 才进入下一阶段；`FAILED` 必须停止，`UNCERTAIN` 必须保持不确定，不能用 close 命令、标签消失、完全闭合或单帧视觉替代真实抓取与配送成功证据。
