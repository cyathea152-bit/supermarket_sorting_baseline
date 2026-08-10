# M4.6-P2c retry8真实抓取验收报告

## 结论

retry8 为 `NOT_ADMITTED`，停止于强制准入门 I：5 个 fresh IK waypoint 中第 4 个不可达。未进入 PREGRASP、FEED、CLOSE、LIFT、RETREAT 或 CARRY_CHECK；没有运行 retry9。`kele_grasp_ready=false`，不允许进入 P3。

## 运行身份

- live run Git HEAD：`0bf5befdc75e03596fe1a72e563a5c9b7a4d4884`
- 官方任务 run_prefix：`run_d9cd64deb927`
- 诊断前缀：`m46_retry8_20260810T214452+0800`
- Server：全新官方固定场景，image ID `sha256:eb0b58a600b85910c2e5392852e9268ca6a5aaca02385ab8a0f69981d833c4b2`
- Client：官方镜像，image ID `sha256:dbe0bfd2c75e34af430e2e79f07c0ab9528d843e6fc6b8ce067216fd28168f0`
- 固定参数：`FIXED_BASELINE=1`、`RANDOMIZE=0`、`RANDOMIZE_OBSTACLES=0`、`TASKS=product_032`、`ENABLE_LIDAR=1`
- 未修改 Server 源码，未读取 Server 内部真值。

## 新鲜公开感知与关联

- Task：新 run prefix 下目标类别为 `kele`。
- YOLO/RGB-D：近距离视角得到连续新鲜 kele Detection；获准关联样本置信度 `0.9461488724`。
- OpenCV ArUco：先在本轮公开 RGB 扫描中实际发现并稳定验证 `28、29、30`；未依据固定场景历史预设 ID。
- SlotAssociation：8 帧稳定关联为 `ArUco 28 / D_L1_C2`。
- 商品—标签投影距离：`0.2124109498 m`，通过 `0.25 m` 门。
- 商品/marker/机器人状态时间偏差：`0.0 s`。
- 新鲜 object center（footprint）：`[0.9348789724, -0.0391555974, 0.9377655422] m`。

## Fresh IK 准入结果

新 GripperGeometry 与显式 tool orientation 已使用。waypoint 结果：

1. `-0.150 m`：成功
2. `-0.120 m`：成功
3. `-0.090 m`：成功
4. `-0.035 m`：失败，`ik_returned_none`
5. `0.000 m`：因前一步失败未计算

因此强制门 I 失败，准入结论为 `IK_UNREACHABLE`。没有通过调阈值、加 offset 或复用旧 IK 强行执行。

## 抓取与证据状态

- pregrasp overlay：`NOT_CREATED`；准入在 PREGRASP 前失败。
- preclose overlay：`NOT_CREATED`。
- CLOSE 前三轴误差：`NOT_AVAILABLE`。
- feed 最大商品位移：`0.0 m`（FEED 未运行）。
- ObjectDisplacementGuard：未触发，门限保持 `0.025 m`。
- 最终夹爪反馈：`0.9972085811`，安全打开。
- ObjectFollowEvidence：`NOT_RUN`。
- GraspVerification：`NOT_RUN`；执行器失败封装记录为 `UNCERTAIN / IK_UNREACHABLE`，不能宣称抓取成功或失败。
- CarryMonitor：`NOT_RUN`。
- `kele_grasp_ready=false`。
- P3：禁止进入。

## 安全与测试

- 导航和机械臂阶段 `/cmd_vel` 均由 `BaseCommandSupervisor` 唯一发布；机械臂运行前确认 desired 为 0、实际 `/cmd_vel=0`。
- 准入失败后，上层抓取器先结束；TTL 后再次确认 `/cmd_vel=0`，再停止 Supervisor。
- 右臂六关节回到近零，脊柱 `0.0060627663 m`，夹爪打开；右臂命令发布者最终为 0。
- 最终完整回归：`219 passed in 8.24s`。
- 历史 `diagnostics/m46_final_tests.txt` 未修改、未删除。
