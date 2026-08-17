# M4.6-P2e PREGRASP观测一致性分析报告

日期：2026-08-11（Asia/Shanghai）

## 结论

retry9 最终分类为 **D. MIXED_OR_UNCERTAIN**。已保存证据只能证明旧 world-frame 单帧门观察到 `61.924 mm` 跳变，不能证明 kele 相对 ArUco 28/货位真实移动。`FEED/CLOSE/LIFT/RETREAT/CARRY_CHECK` 均未执行，`GraspVerification=UNCERTAIN`、`CarryMonitor=UNCERTAIN`、`kele_grasp_ready=false`。retry10 不允许，P3 禁止。

本分析仅使用参赛者公开 RGB/RGB-D、ArUco、odom、joint/FK 与 retry9 已保存证据；未读取或修改官方 Server 内部真值或源代码。

## 1. 证据完整性与稳定窗口

- 运动前 A：`evidence.json` 的 IK admission 只保存了由 8 帧聚合得到的 object/marker 结果，没有保存 8 个原始 RGB-D、marker、depth、joint、odom 样本，不能重新计算该窗口的 median/MAD。
- 运动后 B：只保存 1 个 `PREGRASP` 样本，不满足至少 3 个连续高质量样本的稳定窗口要求。
- 因此不能按 P2e 标准形成两个可重放稳定窗口。缺失证据不能用插值、静态 marker 副本或单帧值替代。

## 2. 商品 world-frame 变化

运动前聚合位置：

```text
[0.9234660601, 3.2346744481, 0.9385898459] m
```

运动后唯一保存位置：

```text
[0.9241573624, 3.2345851532, 0.8766696969] m
```

三轴变化：

```text
dx = +0.0006913022 m =  +0.691 mm
dy = -0.0000892949 m =  -0.089 mm
dz = -0.0619201490 m = -61.920 mm
norm = 0.0619240723 m = 61.924 mm
```

跳变几乎全部来自 world `z` 轴；`x/y` 仅为亚毫米级。

## 3. camera-frame 商品变化

不可计算。retry9 admission 与 `evidence.json` 均未保存 object camera-frame pose。world pose 不能在缺少同一图像时刻的 camera FK/joint 状态时反算为合法 camera pose。

## 4. Marker 28 变化

运动前 admission marker world pose：

```text
[0.8963218560, 3.2296308302, 1.1513307240] m
```

运动后样本的 `slot_world_pose` 与该值逐位相同，因为旧 recorder 写入的是 `ik_payload.target.marker_world_pose` 静态副本，并非 PREGRASP 后重新观测。因此：

- `delta_marker_world`：不可计算；静态副本的表面数值 `0` 不代表 marker 稳定。
- `delta_marker_camera`：不可计算；没有保存 marker camera pose。
- 无法排除 marker 与商品共同发生约 `-62 mm` world `z` 漂移的 `WORLD_TRANSFORM_INCONSISTENCY`。

## 5. marker-relative 商品变化

若错误地把静态 marker 副本当作运动后 marker，算术结果为：

```text
admission object-marker = [+0.027144, +0.005044, -0.212741] m
post      object-marker = [+0.027836, +0.004954, -0.274661] m
delta                   = [+0.000691, -0.000089, -0.061920] m
```

该结果与 world delta 完全相同，说明它没有提供独立的 `T_marker_object` 证据，不能用于确认真实位移。合法 marker-relative 变化为不可计算。

## 6. RGB-D、bbox 与遮挡

运动后唯一保存检测：

```text
bbox = [340.0, 195.5, 412.0, 344.5] px
center = [376.0, 270.0] px
width = 72.0 px
height = 149.0 px
confidence = 0.946230
```

运动前稳定窗口没有保存 bbox；前后 bbox center/width/height/confidence 变化不可计算。`pregrasp.png` 中 kele 仍被完整框出，但单张渲染图不能证明内缩 depth ROI 未落到商品其他表面、货架背景或遮挡物。

以下 P2e 必需量在 retry9 中均未保存，前后变化不可计算：

- valid depth sample count/ratio；
- depth median、MAD、P10/P50/P90；
- bbox truncation；
- occlusion indicator。

因此既不能确认 `DEPTH_ESTIMATION_JUMP`，也不能排除它。

## 7. timestamp / FK 一致性

旧 sample 把 `timestamp/camera_timestamp/object_timestamp/ee_timestamp` 都写成检测消息时间 `1786380308.5530052`，表面最大差为 `0 s`；但 depth、joint、odom、FK、marker 的真实消息时间没有保存。这个 `0 s` 是字段复用，不是完整同步测量。

admission 的 object-marker projection skew 为 `0 s`，只证明当时投影器选择了同 timestamp marker，不证明 PREGRASP 后 camera world transform 使用了同一图像时刻的 spine/head joint。实际 maximum synchronization error 不可计算。因此无法排除 `WORLD_TRANSFORM_INCONSISTENCY`。

## 8. PREGRASP 理论接触检查

使用 retry9 初始公开 object pose、已批准 `0.0265 m` cylinder-center correction、未修改的 GripperGeometry 与第一 waypoint：

```text
PREGRASP grasp center footprint = [0.724340, -0.058295, 0.938590] m
object center footprint         = [0.874340, -0.058295, 0.938590] m
center distance                 = 0.150000 m
object delta in tool frame      = [+0.140864, -0.051523, +0.001624] m
nearest finger-inner reference  = 0.141521 m
```

按 `finger_length=0.095 m`、inner half-opening `0.038 m` 作保守直指段估计，object center 到最近指尖约 `0.047844 m`。即使不利用商品碰撞真值，公开几何仍显示约 48 mm 的名义余量；没有证据表明第一 PREGRASP waypoint 理论上已接触 kele。现阶段不修改 PREGRASP 几何。

## 9. 修复后的判定链

- `kele_detect` 保存 depth/joint/odom 历史，按 RGB capture timestamp 选择最近样本，不再用“最新状态”变换历史图像。
- 每个检测公开 image/depth/joint/odom timestamp、最大同步误差、camera/world pose、bbox、confidence、valid depth count/ratio、median/MAD/percentiles、bbox truncation 与 occlusion indicator。
- ArUco payload 增加当前 marker camera/world pose及各自 timestamp。
- 抓取状态机在机械臂运动前进入独立 `BASELINE_EVIDENCE`，至少收集 3 个稳定高质量样本；PREGRASP 后也至少要求 3 个连续样本。
- `SlotRelativeDisplacementEstimator` 对前后窗口使用逐轴 median/MAD，同时维护 world、marker world 与 marker-relative displacement。
- 只有 world 与 slot-relative 都超过未修改的 `0.025 m` 门且公开质量有效，才输出 `CONFIRMED_DISPLACEMENT`。
- object/marker 共同 world shift 且 slot-relative 稳定输出 `NO_DISPLACEMENT`；低深度质量、遮挡、marker 不稳、时间不同步、窗口不足或 world/slot-relative 冲突输出 `OBSERVATION_UNCERTAIN`。任何 `CONFIRMED_DISPLACEMENT` 或 `OBSERVATION_UNCERTAIN` 都禁止 CLOSE。

未修改：`0.0265 m` correction、GripperGeometry、tool orientation、`0.025 m` 位移门、`0.25 m` ArUco 几何门、M2 安全参数；未增加商品 XYZ offset；`/cmd_vel` 所有权未改变。

## 10. 自动化验证

新增要求的 10 个测试，覆盖共同 world shift、真实 marker-relative 位移、单帧 outlier、低 depth 质量、遮挡、stale joint、timestamp mismatch、多样本门与 world/slot 冲突。

官方 Client 镜像只读全量结果：

```text
240 passed, 2 warnings in 7.88s
```

两条 warning 仅为只读挂载无法写 `.pytest_cache`。测试证据见 `diagnostics/m46_p2e_tests.txt`。

## 11. retry9 最终分类与准入

1. `61.924 mm` 主轴：world `z=-61.920 mm`。
2. camera-frame 商品变化：不可计算。
3. world-frame 商品变化：`[+0.691,-0.089,-61.920] mm`。
4. marker world 变化：不可计算；post 仅有静态副本。
5. marker-relative 商品变化：不可合法计算。
6. depth median/MAD：不可计算。
7. bbox 变化：不可计算；仅有 post bbox。
8. valid depth sample 变化：不可计算。
9. 完整 timestamp 最大误差：不可计算；已存字段的 `0 s` 不代表完整链。
10. PREGRASP 理论接触：名义约 48 mm 指尖余量，不支持已接触结论。
11. 最终分类：`MIXED_OR_UNCERTAIN`。
12. 新逻辑：多帧质量门 + world/marker-relative 双证据；不确定即停止。
13. 最终测试：`240 passed`。
14. retry10：`retry10_not_allowed`。

本阶段停止于 P2e，不进入 P3。
