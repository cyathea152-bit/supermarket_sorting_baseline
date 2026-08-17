# M-YOLO-D1 数据采集说明

本文只使用项目公开 README、公开 ROS2 接口和官方资料中列出的运行参数，不读取
Server 内部商品坐标、布局文件或其他仿真真值。

## 1. 启动指定商品随机种子的 Server

仓库 README 明确使用以下参数控制完整随机开发场景：

```text
SUPERMARKET_RANDOMIZE=1
SUPERMARKET_RANDOMIZE_OBSTACLES=1
SUPERMARKET_SEED=<商品随机种子>
SUPERMARKET_TASKS=all
```

`SUPERMARKET_TASKS=all` 用于完整场景开发和压力测试，不代表正式比赛的订单数量。

以下是本阶段实际验证通过的无头 EGL 启动模板。修改 `collection_seed` 后重新启动
Server，即可获得其他可复现的商品随机布局：

```bash
collection_seed=1

docker run --rm -dit \
  --gpus all \
  --network host \
  --ipc host \
  --name supermarket_sorting_server \
  -e ROS_DOMAIN_ID=99 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e MUJOCO_GL=egl \
  -e SUPERMARKET_HEADLESS=1 \
  -e SUPERMARKET_ENABLE_RENDER=1 \
  -e SUPERMARKET_ENABLE_LIDAR=1 \
  -e SUPERMARKET_USE_GS=1 \
  -e TORCH_EXTENSIONS_DIR=/root/.cache/torch_extensions \
  -e SUPERMARKET_RANDOMIZE=1 \
  -e SUPERMARKET_RANDOMIZE_OBSTACLES=1 \
  -e SUPERMARKET_SEED="${collection_seed}" \
  -e SUPERMARKET_TASKS=all \
  -v supermarket_sorting_cache:/root/.cache \
  supermarket_sorting:server \
  bash -lc "cd /workspace/supermarket_sorting_task && \
    source /opt/ros/humble/setup.bash && \
    python3 examples/supermarket_sorting/supermarket_sorting_server.py"
```

切换 seed 前停止当前 Server。由于命令使用了 `--rm`，停止后容器会自动删除：

```bash
docker stop supermarket_sorting_server
```

然后修改 `collection_seed` 并重新执行完整启动命令。不要修改官方 Server 源码。

## 2. 启动只用于采集的 Client

Client 只保持容器运行，不启动 `scripts/run_baseline.sh`，因此不会执行抓取：

```bash
docker run --rm -dit \
  --gpus all \
  --network host \
  --ipc host \
  --name supermarket_sorting_client \
  -e ROS_DOMAIN_ID=99 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /path/to/supermarket_sorting_baseline:/workspace/baseline:rw \
  supermarket_sorting:client
```

将 `/path/to/supermarket_sorting_baseline` 替换为本仓库的宿主机绝对路径。

## 3. 检查公开 RGB 相机

```bash
docker exec supermarket_sorting_client bash -lc '
source /opt/ros/humble/setup.bash
ros2 topic info /head_camera/color/image_raw --verbose
timeout 10 ros2 topic echo \
  /head_camera/color/image_raw --once --field width
timeout 10 ros2 topic echo \
  /head_camera/color/image_raw --once --field height
'
```

官方资料给出的头部 RGB 分辨率为 `640×480`。如果没有持续收到图片，应先排查
Server 渲染和 ROS2 通信，不应生成占位图片。

## 4. 按 seed 采集

每个 seed 使用独立目录。以 seed 1 为例：

```bash
docker exec -it supermarket_sorting_client bash -lc '
cd /workspace/baseline
source /opt/ros/humble/setup.bash
python3 tools/capture_yolo_dataset.py \
  --output datasets/raw/kele \
  --scene seed_001 \
  --interval 0.5
'
```

移动机器人或调整头部视角，使目标的距离、方向、遮挡和图中位置发生真实变化。
完成一个场景后使用 `Ctrl+C` 停止，随后检查数量和质量：

```bash
find datasets/raw/kele/seed_001 -type f -name '*.jpg' | wc -l

docker exec supermarket_sorting_client bash -lc '
cd /workspace/baseline
python3 tools/check_yolo_capture.py \
  --input datasets/raw/kele/seed_001
'
```

如果只验证采集链路，可使用 `--max-images 5` 让节点保存指定数量后自动退出。

## 5. 正式采集计划

计划使用以下十个商品随机种子：

```text
seed_001  seed_002  seed_003  seed_004  seed_005
seed_006  seed_007  seed_008  seed_009  seed_010
```

目标总量：

- 包含 `kele` 的正样本：300～500 张以上；
- 不包含 `kele`、且经过人工确认的负样本：50～100 张；
- 优先保证场景和视角多样性，不以重复连续帧凑数量。

每组 seed 应覆盖：

- 近、中、远距离；
- 正视、侧视、斜视；
- 画面中心和边缘；
- 无遮挡和部分遮挡；
- 单目标和多商品同画面；
- 包含 `kele` 和不包含 `kele` 的画面；
- 不同机器人位置和头部视角。

原始图片位于 `datasets/raw/kele/*/*.jpg`，已被 Git 忽略。完成正式采集后，这些图片
仍需人工绘制真实 bounding box；不得使用现有检测器预测、固定坐标、随机框或仿真真值
冒充人工标签。
