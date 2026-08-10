# M4.5 配送平台锚点合法来源审计

日期：2026-08-07

## 审计范围

只审计参赛者仓库中合法可见的资料：根目录 `README.md`、`config/`、既有 `diagnostics/`、baseline 脚本与参赛者实现。没有打开或搜索官方 Server 源码，没有读取场景对象 pose、配送台真值或任务内部状态。

## 发现

- `README.md` 仅说明随机障碍生成时会检查“货架入口至配送台入口存在通路”，没有给出配送平台世界坐标、方向、尺寸或视觉标识。
- `config/delivery_platform.yaml` 的 `world_pose` 明确为 null，来源为 `EXPLICIT_CONFIGURATION_OR_PUBLIC_SENSOR_REQUIRED`。
- 既有诊断和 baseline 没有可追溯的官方配送 pose。
- 当前公开 ROS Topic 审计尚未发现配送平台专用 pose 或检测 Topic。

## 结论

不存在可直接采用的官方公开 DeliveryPlatformPose，来源 A 不成立。不得填写猜测坐标，也不得从 Server 文件或 target/product ID 推断位置。

已实现 `tools/calibrate_delivery_platform.py` 作为来源 B 的合法标定工具。它只接受公开 RGB、对齐 Depth、CameraInfo、odom 和 joint_states，通过人工确认的公开图像 ROI 计算平台中心、方向和尺寸，并保存图片、深度/机器人状态/变换证据。未获得至少三帧新鲜公开传感器样本时不会输出有效锚点。

在完成至少三次 Server 重启复测并证明平台位置误差小于安全容差之前：

- `config/scene_calibration.yaml` 保持 world_pose=null；
- `DELIVERY_PLATFORM_POSE_UNKNOWN` 继续阻止配送导航；
- 不允许真实放置或 DONE。
