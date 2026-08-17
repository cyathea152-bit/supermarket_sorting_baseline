# M4.6-P2b retry6/retry7 抓取几何离线分析

日期：2026-08-10（Asia/Shanghai）

本分析只使用参赛者可见的 RGB/RGB-D 检测、里程计、关节反馈、FK、ArUco 关联和已保存关键帧。未读取或修改官方 Server 内部商品、货架或碰撞真值。

## 证据范围与限制

- retry6：`diagnostics/m46_grasp_runs/run_live_resume_retry6/`
- retry7：`diagnostics/m46_grasp_runs/run_live_resume_retry7/`
- 两轮均执行到 `CARRY_CHECK`，最终分别为 `FAILED/LOST` 和 `FAILED/LOST`。
- 现有运行器把五个笛卡尔 waypoint 的 `FEED` 样本统一记录为 `PREGRASP`，且没有保存逐 feed 图像。本文通过实际 EE FK 与五个 waypoint 的最近距离恢复 step；被夹爪完全遮挡的时段不能伪造商品位置。
- `object_center` 下文指 bbox 内缩深度得到的公开视觉表面点，沿 footprint `+x` 加 `0.0265 m` 圆柱半径补偿后的估计中心。

## 机器人夹爪只读交叉标定

只读参考 `/mnt/data/4/supermarket_sorting_task` 的机器人运动学、末端姿态和旧公开抓取客户端，不使用其中的商品世界坐标：

- G2 左右指滑轨范围各为 `0.04 m`，有效开口约 `0.08 m`。
- 指部网格长轴范围约 `0.095 m`。
- 旧客户端经过 teleop 验证的 `GRASP_OFFSET=[0.00,-0.01,+0.023] m` 表示 EE 目标相对商品中心的偏移。
- 因而与该经验标定一致的 EE 到有效夹持中心变换为：

  `ee_to_grasp_center = [0.000,+0.010,-0.023] m`

- 已验证的 KDL tool orientation 为：

  ```text
  [[ 0.93909533, -0.34348620,  0.01082593],
   [ 0.34365571,  0.93870412, -0.02711702],
   [-0.00084802,  0.02918586,  0.99957364]]
  ```

retry6/retry7 使用 identity tool orientation，并把视觉中心补偿后的位置直接当成 EE 目标，同时另加 `y=-0.02 m`、`z=+0.05 m`。若套用上述有效夹持中心变换，其 nominal 夹持中心相对商品中心为：深度 `0 mm`、横向 `-10 mm`、高度 `+27 mm`。也就是说，EE 原点不能视为夹持中心；当前命令在名义上已让两指有效中心高于罐体视觉中心约 `27 mm`。

## A. 商品视觉中心相对 EE / 预测夹持中心误差

坐标顺序均为 footprint frame 的 `forward, lateral, vertical`，正值表示商品位于 EE 或夹持中心的正方向。

| 运行 | 使用的最后一个 CLOSE 前可见样本 | 商品中心减 CLOSE 起始 EE | 商品中心减预测夹持中心 |
|---|---:|---:|---:|
| retry6 | `1786345672.346` | `[+7.6,-16.2,-31.0] mm` | `[+7.6,-26.2,-8.0] mm` |
| retry7 | `1786346900.747` | `[+35.8,+52.0,-0.9] mm` | `[+35.8,+42.0,+22.1] mm` |

retry7 的最后可见样本已经是被推动后的罐体位置；它不是新的静态标定点。以 retry7 初始稳定商品位置比较，CLOSE 起始时 lateral 偏差约 `+35 mm`、EE 高于商品约 `48 mm`。

## B. 两指夹持中心相对 EE frame 的偏移

本轮采用公开机器人模型和旧客户端已验证抓取偏移交叉得到的有效变换：

```text
EE frame -> grasp center = [0.000, +0.010, -0.023] m
```

这是一项机器人夹爪经验标定，不是商品真值。后续所有目标必须经过：

```text
public RGB-D object center
  -> desired grasp center
  -> inverse(EE-to-grasp-center) EE target
```

## C. CLOSE 前商品位于哪里

- retry6：CLOSE 起始图像中罐体上缘位于夹爪主体前方并偏一侧；按最后可见 3D 样本，lateral 已偏离预测夹持中心约 `26 mm`。商品没有得到“两指内侧均有余量”的证据，结论为“靠近一侧指/指尖前方”，不能判定为两指之间。
- retry7：CLOSE 起始图像中罐体明确位于图像左侧指外侧/左指接触区域，预测夹持中心 lateral 误差约 `42 mm`；不是两指之间。

相机左右与 footprint lateral 的符号受视角影响，因此安全门使用数值误差和左右指投影，不仅靠“图像左/右”文字判断。

## D. 商品第一次发生横向/空间突移的 feed step

- retry6：step1/step2 可见阶段商品位移仅为毫米级；之后被夹爪遮挡。第一次重新可测的大位移出现在 `CLOSE`，为 `0.165 m`，随后达到约 `0.200 m`。严格结论只能是“step2 之后、CLOSE 期间之前或之内”，无法从现有证据确定 step3、step4 还是 step5 首碰。
- retry7：第一次超过 `0.025 m` 的位移发生在 `1786346900.372`，当时实际 EE 最近于 waypoint 4（`forward_offset=-0.035 m`），观测位移约 `0.171 m`；下一可见估计仍偏离初始位置约 `0.059 m`。因此 retry7 在第 4 个 feed step 已经推动商品，本应在 CLOSE 前终止。

## E. 主导失败项

证据排序如下：

1. **夹持中心/高度变换缺失是共同结构性错误。** 现有 nominal 夹持中心高于商品中心约 `27 mm`，且 identity tool orientation 没有使用旧机器人抓取姿态定义。
2. **retry7 的横向偏差是直接失败主因。** 简单追加 `-0.02 m` 后，最后可见 lateral 误差扩大到约 `42 mm`，商品在 step4 已被推走。
3. **retry6 的横向误差也超过拟定 `15 mm` 对中阈值。** 最后可见 lateral 约 `26 mm`，之后证据被遮挡。
4. **没有证据支持继续盲目增加前插深度。** retry7 在 final feed 前已发生突移；`final feed=0.0 m` 应保持。
5. tool orientation 与旧验证姿态不同，属于必须显式配置并重新做 fresh IK/overlay 验证的风险项，但仅凭现有两轮不能把它单独量化为唯一主因。

## 现有 feed 轨迹审计

误差使用 `object_center - predicted_grasp_center`；`不可测` 表示该 step 最近样本中商品被遮挡，不能沿用旧位置冒充当前证据。

| 运行 | step | forward offset | 最近实际 EE 到 waypoint | 对中误差 `[forward,lateral,vertical]` | 结论 |
|---|---:|---:|---:|---:|---|
| retry6 | 1 | `-0.150 m` | `8 mm` | `[+144,+8,-31] mm` | 安全预抓距离 |
| retry6 | 2 | `-0.120 m` | `24 mm` | `[+144,+8,-31] mm`（同一最近可见帧） | 商品仍稳定 |
| retry6 | 3 | `-0.090 m` | `28 mm` | 不可测 | 遮挡 |
| retry6 | 4 | `-0.035 m` | `39 mm` | 不可测 | 遮挡 |
| retry6 | 5 | `0.000 m` | `36 mm` | 不可测 | 遮挡；不得据此 close |
| retry7 | 1 | `-0.150 m` | `16 mm` | `[+151,+8,-30] mm` | 安全预抓距离 |
| retry7 | 2 | `-0.120 m` | `22 mm` | `[+110,+26,-8] mm` | lateral 已增大 |
| retry7 | 3 | `-0.090 m` | `13 mm` | 不可测 | 遮挡 |
| retry7 | 4 | `-0.035 m` | `28 mm` | 商品位移 `171 mm` | 必须中止 |
| retry7 | 5 | `0.000 m` | `26 mm` | 不可测 | 不应到达 CLOSE |

## 离线结论

retry6/retry7 都没有形成“罐体位于两指之间”的可审计 CLOSE 准入证据。retry7 已证明固定横向 offset 调参会在 CLOSE 前推走商品。下一实现必须先引入显式 `GripperGeometry`、三轴 `PreCloseAlignmentCheck`、图像 overlay 和 `ObjectDisplacementGuard`；任何 `MISALIGNED/UNCERTAIN` 或 feed 位移都必须禁止 close。
