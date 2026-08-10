# P2d IK可达性分析

## 结论

retry8 当前底盘位姿下，原 5 点轨迹属于 `B_STEP4_AND_FINAL_UNREACHABLE`：第 4 点和 final 本身都不可达。MultiSeed、全合法 spine 扫描、小范围 tool orientation 扫描和替代臂路径均不能让当前底盘位姿下的 final 可达。

保持商品世界夹持中心不变，将机器人底盘沿自身前向安全接近 `0.06 m` 后，使用配置 tool orientation、spine `0.30 m` 和原 5 点直线路径可得到完整连续解。该方案 `TrajectoryAdmission=PASS`，最大相邻关节跳变 `0.3345826789 rad`，小于 `0.65 rad` 门限。

这不是商品 XYZ offset：底盘重定位前后计算出的世界夹持中心完全相同，残差 `0.0 m`。正式运行必须在新场景通过 Supervisor/LaserScan 完成底盘接近，并重新获取 Detection、ArUco、RGB-D 和完整轨迹 IK。

## 1. Final waypoint 是否可达

- retry8 原位姿、spine `0.11 m`：final 不可达。
- 目标 EE x 从 step3 的约 `0.8486 m` 增加到 step4 的约 `0.9036 m` 和 final 的约 `0.9386 m`，进入当前底盘位姿下解析 IK 的几何不可达区。
- final 对 previous/current/model midpoint/上下四分位 5 类 seed 均为 `ik_returned_none`，不是 seed 选错造成。

## 2. 第4点为何不可达

第 4 点在 nominal spine 下同样对全部 5 类 seed 返回 `ik_returned_none`，并非关节限位验证或连续性门拒绝。全 spine 合法范围扫描也没有在原配置方向下得到 step4+final 全通，因此直接原因是当前 base standoff 下的臂几何工作空间不足。

## 3. MultiSeed 结果

合法 seed 顺序为：previous solution、当前关节状态、模型 midpoint、模型 lower quartile、模型 upper quartile。轨迹求解已确认 step1→step2→step3 使用 previous solution seed；无随机搜索。

nominal 结果：前三点成功，第 4/final 对全部 seed 失败。MultiSeed 能排除分支选择问题，但不能制造几何上不存在的解。

## 4. Spine 扫描

- 模型真实限位：`[-0.04, 0.87] m`。
- retry8 原底盘位姿：0 个 spine 候选能使全部 5 点可达。
- 底盘前移 `0.06 m` 后：`0.14–0.30 m` 的多个 spine 候选完整可达。
- 按全部可达、最小关节裕度、最大跳变和 FK residual 评分，选择 `0.30 m`。

## 5. Orientation 扫描

围绕当前配置方向扫描了单轴 ±3°/±5°及小范围 pitch-yaw 组合，没有恢复 identity 姿态。yaw `-3°/-5°` 能让第 4 点可达，但 final 仍不可达。因此 orientation 调整对最佳方案不必要；最终保留配置 tool orientation。

## 6. 是否替换原直线路径

当前底盘位姿下 final 本身不可达，改变中间 waypoint 不能解决终点可达性。retimed straight 和非负高度 elevated arc 均未通过。

底盘安全前移 `0.06 m` 后原路径全部可达，因此最佳方案无需改变原 5 点或最终夹持几何。

## 7. 最佳连续 trajectory

- 必要前置动作：底盘沿自身前向 `0.06 m`，必须由 BaseCommandSupervisor 唯一发布 `/cmd_vel`，并受 LaserScan 0.55 m 急停保护。
- spine：`0.30 m`
- tool orientation：保持 `config/gripper_geometry.yaml` 配置值。
- forward offsets：`[-0.150, -0.120, -0.090, -0.035, 0.000] m`
- 全部 waypoint：PASS
- final 世界夹持中心残差：`0.0 m`

## 8. Joint margin 与 FK residual

每点 7 维顺序为 `[spine, right_arm_joint1..6]`。

| step | offset m | minimum margin | max delta rad | worst joint | FK position residual m |
|---:|---:|---:|---:|---:|---:|
| 1 | -0.150 | 0.340 | N/A | N/A | 1.623e-9 |
| 2 | -0.120 | 0.340 | 0.14445 | 3 | 1.019e-9 |
| 3 | -0.090 | 0.340 | 0.15624 | 3 | 1.469e-9 |
| 4 | -0.035 | 0.340 | 0.33458 | 3 | 1.428e-9 |
| 5 | 0.000 | 0.340 | 0.27495 | 3 | 2.197e-9 |

所有 orientation residual 为 `0.0 rad`。完整逐关节裕度和 joint solution 见 `diagnostics/m46_p2d_reachability_analysis.json`。

## 9. Retry9 准入判断

离线运动学与轨迹测试允许启动一个全新官方固定 Server 进行 fresh retry9 前置准入，但旧 retry8 pose/IK 不得直接执行。新场景必须先重新发现目标和货架关联；底盘 fine approach 后必须再次获取 fresh object pose，并重新得到 `TrajectoryAdmission=PASS`，才允许机械臂移动。

当前仍为：`kele_grasp_ready=false`，P3 禁止。
