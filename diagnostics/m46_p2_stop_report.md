# M4.6 P2 安全停止报告

日期：2026-08-10（Asia/Shanghai）

## 最终验证状态

- Git 基线：`v2.1`，HEAD `e6714673660237887de960a7bf13d89cfdbff09c`；P2 改动与证据尚未提交。
- 完整自动化回归：`206 passed in 7.38s`，见 `diagnostics/m46_post_retry7_tests.txt`。
- 官方 Client 内 CUDA 实算成功：PyTorch `2.7.1+cu128`，GPU `NVIDIA GeForce RTX 5060 Laptop GPU`，矩阵乘法完成。
- `/cmd_vel` 只有 `base_command_supervisor` 一个 publisher。
- 最终 `/baseline/cmd_vel_desired` publisher count 为 0。
- 最终右臂 command publisher count 为 0；右臂已回中、夹爪打开、脊柱接近零，见 `diagnostics/m46_safe_arm_return_after_retry7.json`。

## 本轮修复

- 保留 Carry 三态语义：`HELD -> True`、`LOST -> False`、`UNCERTAIN -> None`，不再把证据不足改写为明确失败。
- 抓取节点先等待脊柱与头部共同视场稳定，再清空旧关联并重新积累公开传感器证据。
- kele 闭合目标恢复为配置标定值 `0.08`；闭合后若实际位置仍约 `0.08`，不会产生虚假的非零夹持间隙证据。
- 公开 RGB-D bbox 深度使用内缩区域中值；本轮独立八帧高度波动约为 `2e-8 m`。
- 抓取中心采用公开视觉标定：表面到中心前向补偿 `0.0265 m`、横向补偿 `-0.02 m`、高度补偿 `+0.05 m`；最后进给仍为 `0.0 m`，没有继续向货架内盲推。
- Live 抓取的商品中心到标签投影门收紧为 `0.25 m`。该门只验证公开几何，不使用 ArUco ID 推断商品类别。

## 真实预检

- retry6 独立八帧关联：`kele -> ArUco 28 -> D_L1_C2`，八帧稳定，fresh IK 五点全部通过，见：
  - `diagnostics/m46_live_slot_association_retry6.json`
  - `diagnostics/m46_live_grasp_ik_retry6.json`
- retry7 独立八帧关联：`kele -> ArUco 28 -> D_L1_C2`，八帧稳定，fresh IK 五点全部通过，时间差为 0，见：
  - `diagnostics/m46_live_slot_association_retry7.json`
  - `diagnostics/m46_live_grasp_ik_retry7.json`
- 两轮导航均使用 `AStarPlanner -> PathFollower -> BaseCommandSupervisor`，没有直接发布 `/cmd_vel`，没有降低 `0.55 m` 急停距离。

## retry6 真实结果

- 完整执行 `OPEN -> PREGRASP -> FEED -> CLOSE -> LIFT -> RETREAT -> CARRY_CHECK`。
- `GraspVerification = FAILED`，`CarryMonitor = LOST`。
- 夹爪最终位置约 `0.0821`，为完全闭合，说明罐体没有进入两指之间。
- 关键帧显示罐体被横向推出并掉落；没有进入运输。
- 证据：`diagnostics/m46_grasp_runs/run_live_resume_retry6/evidence.json`。

## retry7 真实结果与停止原因

- 只增加 `-0.02 m` 横向公开视觉补偿，其余抓取变量保持不变。
- 完整执行到 `CARRY_CHECK` 后仍得到：
  - `GraspVerification = FAILED`
  - `CarryMonitor = LOST`
  - 夹爪最终位置约 `0.0811`
- 关键帧明确显示罐体未进入两指之间并掉落；没有进入运输。
- 同时出现关联冲突：独立预检稳定为 `ArUco 28 / D_L1_C2`，抓取节点新采样却接纳了相邻的 `ArUco 29 / D_L1_C3`，投影距离约 `0.298 m`。
- 证据：`diagnostics/m46_grasp_runs/run_live_resume_retry7/evidence.json`。
- 该冲突触发阶段停止条件“真实 ArUco 无法稳定关联货位”；因此不执行 retry8，不开始配送平台标定或后续真实配送。
- 软件门已修正：`0.298 m` 的孤立相邻标签现在会被 `0.25 m` 公开几何阈值拒绝，并保持 `UNCERTAIN`，不会执行抓取。

## 准入结论

- `aruco_search_ready = true`（P1 已提交）
- `kele_grasp_ready = false`
- `carry_monitor_ready = true`（真实 LOST 已正确阻止配送）
- `delivery_anchor_ready = false`
- `fixed_kele_closed_loop_ready = false`
- `randomized_kele_ready = false`
- `random_obstacle_kele_ready = false`
- `nine_class_perception_ready = false`
- `nine_class_grasp_ready = false`
- `M5_ENGINEERING_ENTRY = false`
- `FULL_COMPETITION_ENTRY = false`

本轮没有把 close、标签消失、完全闭合或空视觉证据解释为成功；所有 `FAILED/LOST` 都在配送前停止。
