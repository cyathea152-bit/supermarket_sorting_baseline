# M4.6-P2f实时证据链验证报告

日期：2026-08-11（Asia/Shanghai）

## 结论

P2f 停止于第一轮 STATIC 门禁。最终静止采集持续 `6.016 s`，获得 `49` 个 kele object-only 公开 RGB-D 样本，但没有获得任何可与之同步的 ArUco 28 样本，联合样本数和合格样本数均为 `0`。因此无法形成要求的至少 10 个高质量 `T_marker_object` 样本，不能测量 marker 或 slot-relative 噪声，也不能合法输出 `NO_DISPLACEMENT`。

按阶段停止规则，`SPINE_MOVE`、`ARM_SAFE_PREGRASP`、`FEED`、`CLOSE`、retry10 和 P3 均未执行。最终结论为 `OBSERVATION_UNCERTAIN`，`retry10_allowed=false`。

本轮只使用参赛者公开 RGB/RGB-D、ArUco、joint、odom 与 FK；未读取或修改官方 Server 内部真值或源代码。

## 1. 基线与干净场景

- 分支：`v2.1`
- HEAD：`a1ea56cc3cf7ce3739d31d0d427ca2de4dcbe297`
- run prefix：`run_0e6d81fe3318`
- Server image：`sha256:eb0b58a600b85910c2e5392852e9268ca6a5aaca02385ab8a0f69981d833c4b2`
- Client image：`sha256:dbe0bfd2c75e34af430e2e79f07c0ab9528d843e6fc6b8ce067216fd28168f0e`
- 场景参数：`FIXED_BASELINE=1`、`RANDOMIZE=0`、`RANDOMIZE_OBSTACLES=0`、`TASKS=product_032`、`ENABLE_LIDAR=1`
- 干净场景启动后 `/task` publisher count 为 `1`，未沿用 retry9 object pose、marker pose、IK、bbox 或 slot association。

## 2. 新鲜公开关联与 Marker 可见性

本轮新鲜公开数据重新得到：

```text
kele -> ArUco 28 -> D_L1_C2
sample_count = 5
projection_distance = 0.17234928097035918 m
confidence = 0.9027899503707886
```

该结果证明新场景中曾经存在合法公开关联，但只有 5 个样本，不满足 P2f baseline 的 10 样本门。完整近视角头部扫描的 326 个图像帧验证了 ArUco `28/29/30/32/36/37`，说明 detector 能看到 marker 28；但最终静止单视角的 6 秒采集中 marker 28 没有进入 integrated world-track，不能把扫描期 marker 静态复制到之后的 object 帧。

证据：`diagnostics/m46_p2f_fresh_slot_association.json`、`diagnostics/m46_p2f_close_full_aruco_scan.json`。

## 3. STATIC 结果

最终静止状态：底盘、spine、头部和右臂均未发送新命令。采集结果：

```text
duration                         6.016487858 s
partial object samples          49
joined object+marker samples     0
qualified samples                0
marker refresh count             0
marker refreshed each sample     false
STATIC gate                      FAILED
```

STATIC 失败原因是无法同时取得 fresh marker 28 与高质量 kele RGB-D，而不是观测到已确认的商品相对货位位移。

## 4. Object camera/world 噪声

49 个 object-only 样本的原始统计为：

```text
object camera mean [m]  [0.4864963364, 0.4220209183, 1.1240000000]
object camera std  [m]  [2.22e-16, 2.78e-16, 6.66e-16]
object camera MAD  [m]  [0, 0, 0]
object camera range[m]  [0, 0, 0]

object world mean  [m]  [0.9156201971, 3.2398684113, 0.9777874440]
object world std   [m]  [1.454e-7, 8.002e-9, 1.464e-15]
object world MAD   [m]  [1.235e-7, 6.798e-9, 8.882e-16]
object world range [m]  [4.882e-7, 2.687e-8, 4.663e-15]
```

这些数值只描述被重复发布的 object-only 结果，且所有帧都有遮挡指标，不能作为“合格公开传感器正常噪声”去调整门限。`ObjectDisplacementGuard` 保持 `0.025 m` 不变。

## 5. Marker camera/world 与 T_marker_object 噪声

最终静止窗口中 marker 28 样本数为 `0`：

```text
marker camera std/MAD/range    unavailable
marker world std/MAD/range     unavailable
T_marker_object std/MAD/range  unavailable
```

缺失 marker 时不生成伪 pose、不复制旧 marker timestamp，也不把“未见变化”解释成 `NO_DISPLACEMENT`。

## 6. Depth 质量与 bbox

最终静止 object-only 样本：

```text
bbox xywh                 [569, 456, 51, 45] px
bbox center               [594.5, 478.5] px
bbox std/MAD/range        [0, 0, 0, 0] px
confidence range          [0.9045116901, 0.9045656323]
valid depth count         1760
valid depth ratio         1.0
depth median              1.124 m
depth MAD                 0.025 m
depth P10/P50/P90         1.099 / 1.124 / 1.386 m
depth P10-P90 spread      0.287 m
occlusion indicator       true
```

bbox 中心已接近图像底边；P90 比中值远 `0.262 m`，深度跨度达到 `0.287 m`。新增 depth spread 检查把该背景污染标记为遮挡。由于 STATIC 未通过，没有机械臂观察姿态，故 depth quality change 与 bbox before/after change 均为 unavailable。

## 7. Timestamp 真实性

collector 分别保存 RGB、depth、joint、odom、marker timestamp，不再把 Detection timestamp 复制到所有字段。最终 partial 样本中 RGB-depth skew 为：

```text
minimum  0.030196905 s
mean     0.041472537 s
maximum  0.049110413 s
```

由于没有 joined marker 样本，五路 timestamp 的合法 maximum skew 不可计算，不能用 partial 的 RGB-depth skew 替代。因此 timestamp 实现路径通过自动化测试，但本次 STATIC 没有获得完整五路实时验收数据。

## 8. ObservationQuality 工作情况

`ObservationQuality` 没有接纳污染样本：

- object partial 帧的 `occlusion_indicator=true`；
- marker 28 缺失，所有联合候选因 `PUBLIC_SAMPLE_MISSING` 被拒绝；
- 低质量或不完整样本既不进入 `CONFIRMED_DISPLACEMENT`，也不进入 `NO_DISPLACEMENT`；
- 对外分类保持 `OBSERVATION_UNCERTAIN`。

## 9. Spine 与安全机械臂观察测试

```text
SPINE_MOVE          NOT_RUN_STATIC_GATE_FAILED
ARM_SAFE_PREGRASP   NOT_RUN_STATIC_GATE_FAILED
```

没有发送 spine 或机械臂命令，没有让夹爪靠近商品，也没有执行正常 PREGRASP、FEED 或 CLOSE。

## 10. retry9 的约 60 mm z 跳变

P2f 没有再次执行机械臂运动，因此没有形成合法的运动前后 joint/object/marker 联合窗口，不能复现或重新分类 retry9 的约 `-60 mm world z` 跳变。本轮只能确定当前失败链路包含：

1. object bbox 靠近图像底边并发生深度背景污染，属于 `DEPTH_ESTIMATION_JUMP / OCCLUSION` 风险；
2. 最终静止视角不能持续刷新 marker 28，slot-relative 链路不可用；
3. 无合格 `T_marker_object`，故不能检验或排除 `WORLD_TRANSFORM_EFFECT`。

## 11. ObjectDisplacement 分类可靠性

软件自动化已覆盖并通过：多样本 baseline、每帧 marker 刷新、真实独立 timestamp、静止 slot-relative 噪声、object/marker 共同 world motion、camera pose jump、depth 质量下降和安全 arm joint 变化。逻辑能够输出：

```text
NO_DISPLACEMENT
CONFIRMED_DISPLACEMENT
OBSERVATION_UNCERTAIN
```

但实时场景未满足 STATIC 联合证据门，因此只能证明“不完整/低质量证据会安全拒绝”，尚不能证明系统在真实 spine 与安全 arm 运动中稳定区分 world 漂移和商品相对货位运动。

## 12. 自动化测试与准入

最终全量回归：

```text
248 passed in 8.33s
```

测试证据：`diagnostics/m46_p2f_tests.txt`。

retry10 的 A–G 准入条件没有同时满足：A/B/C/F/G 未通过或未运行；D/E 的软件路径与安全拒绝已验证，但没有完整五路 STATIC 样本。因此：

```text
retry10_allowed = false
P3_allowed      = false
```

本阶段停止于 P2f，等待下一条指令。
