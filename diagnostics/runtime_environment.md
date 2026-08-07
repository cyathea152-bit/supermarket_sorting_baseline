# 运行环境验证

日期：2026-08-07（Asia/Shanghai）

## 官方镜像

```text
supermarket_sorting:client
  sha256:dbe0bfd2c75e34af430e2e79f07c0ab9528d843e6fc6b8ce067216fd28168f0e
supermarket_sorting:server
  sha256:eb0b58a600b85910c2e5392852e9268ca6a5aaca02385ab8a0f69981d833c4b2
```

## 官方 Client 检查

以下检查均在新建的本地 `supermarket_sorting:client` 临时容器中通过：

```text
ros2_help: ok
Python 3.10.12
rclpy ok
cv2 4.10.0
numpy 1.26.4
torch 2.7.1+cu128
cv_bridge ok
ROS_DOMAIN_ID=99
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
PYTHONPATH=/opt/ros/humble/lib/python3.10/site-packages:/opt/ros/humble/local/lib/python3.10/dist-packages
LD_LIBRARY_PATH=/opt/ros/humble/lib/x86_64-linux-gnu:/opt/ros/humble/lib:/usr/local/nvidia/lib:/usr/local/nvidia/lib64
DISPLAY=未设置（符合 Client 预期）
```

Client 使用 ROS2 Humble 和 host 网络。其环境与 README 一致，并与当前运行的 Server 同为 `ROS_DOMAIN_ID=99` 和 `rmw_cyclonedds_cpp`。

## 已观测的 ROS2 通信

新建的官方 Client 容器可以看到全部要求 Topic：

```text
/supermarket_sorting/task
/slamware_ros_sdk_server_node/odom
/slamware_ros_sdk_server_node/scan
/tf
/joint_states
/head_camera/color/image_raw
/head_camera/aligned_depth_to_color/image_raw
```

控制 Topic `/cmd_vel` 也可见。任务 Topic 有一个 transient-local、reliable 发布者 `/MMK2_mujoco_node`，并成功读取消息。观测到 scan 约 3.7 Hz、odom 约 23.5 Hz。scan 低于 README 所述默认 12 Hz；在官方 Server 精确入口下重新测量前，不应把该数值当作正式性能基线。

观测到的节点：

```text
/MMK2_mujoco_node
/retail_detect
/supermarket_sorting_formal_client
```

## 范围限制：官方 Server 入口

已有运行中的 Server 使用官方镜像、host 网络、host IPC、GPU、domain 99 和 CycloneDDS，但其命令为：

```text
python3 /workspace/baseline/scripts/run_cpu_validation_server.py
```

这不是 README 指定的 `examples/supermarket_sorting/supermarket_sorting_server.py`。因此上述 Topic 和频率结果证明的是“当前自定义验证 Server 与官方 Client 镜像之间通信正常”，不能替代干净的官方 Server 启动验证。

现有 Server 已占用 8 GiB GPU 的大部分显存。本轮没有停止用户已有 Server，也没有并发启动第二个 3DGS Server，以免造成 GPU OOM 或 Topic 冲突。本报告未声称仿真任务通过。

后续完成官方 Server 验证时，应先保存并结束当前自定义运行，明确停止该容器，然后在显存空闲时按 README 精确启动固定 Baseline Server 和 Client，重复 `commands.md` 中记录的 Topic 列表、任务消息、scan 频率和 odom 频率检查。
