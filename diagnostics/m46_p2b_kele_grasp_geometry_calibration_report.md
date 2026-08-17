# M4.6-P2b kele 抓取几何标定报告

日期：2026-08-10（Asia/Shanghai）

## 1. 当前 HEAD 和提交

- 分支：`v2.1`
- 当前 HEAD：`ed666adce35b8fce2b3f6383c311fd6e1a1a9378`
- 提交：`安全：提交P2抓取证据门与retry失败检查点`
- 该保护性提交如实保存 retry6/retry7 的 `FAILED/LOST` 证据，没有声称抓取通过。
- 本 P2b 几何实现、分析和报告当前尚未提交。
- 旧的未跟踪 `diagnostics/m46_final_tests.txt` 仍原样保留，但其 `197 passed` 与当前结果不一致，未纳入保护性提交。

## 2. 最终测试数量

- 原 P2 回归：`206 passed`
- 新增指定测试：9 项
- P2b 完整回归：`215 passed in 8.34s`
- `git diff --check` 和三份修改脚本的 `py_compile` 均通过。

## 3. retry6/retry7 失败几何分析

完整数值与 feed 表见 `diagnostics/m46_grasp_geometry_analysis.md`。

- retry6 最后一个 CLOSE 前可见样本相对预测夹持中心误差：`forward=+7.6 mm`、`lateral=-26.2 mm`、`vertical=-8.0 mm`。step2 后商品被夹爪遮挡；首次重新可测突移发生在 CLOSE，约 `0.165 m`，无法诚实细分到 step3/4/5。
- retry7 最后一个 CLOSE 前可见样本相对预测夹持中心误差：`forward=+35.8 mm`、`lateral=+42.0 mm`、`vertical=+22.1 mm`。商品在 waypoint 4（`forward_offset=-0.035 m`）附近已经突移约 `0.171 m`，本应在 CLOSE 前中止。
- 共同结构问题是把 EE 原点直接当成夹持中心，使 nominal 夹持中心高于商品约 `27 mm`；retry7 又叠加明显横向偏差。
- 没有证据支持继续增加前插深度，final feed 保持 `0.0 m`。

## 4. GripperGeometry

显式配置位于 `config/gripper_geometry.yaml`：

```text
ee_to_grasp_center_x =  0.000 m
ee_to_grasp_center_y = +0.010 m
ee_to_grasp_center_z = -0.023 m
finger_length = 0.095 m
finger_inner_offset = 0.002 m
effective_grasp_width = 0.080 m
tool_orientation =
[[ 0.93909533, -0.34348620,  0.01082593],
 [ 0.34365571,  0.93870412, -0.02711702],
 [-0.00084802,  0.02918586,  0.99957364]]
```

来源仅为公开机器人模型和旧任务仓库的机器人运动学/已验证抓取姿态定义；没有读取或复制旧商品世界坐标，也没有读取 Server 真值。

## 5. EE 原点与实际夹持中心关系

新目标链为：

```text
RGB-D surface point
  -> cylinder center (+0.0265 m public visual radius correction)
  -> desired grasp center
  -> EE target = desired center - R * ee_to_grasp_center
```

不再使用 `object_center -> EE target`。旧的盲目 `lateral=-0.02 m` 和独立 `z=+0.05 m` 已被显式变换取代。

## 6. PreCloseAlignment 设计

状态：`ALIGNED / MISALIGNED / UNCERTAIN`。

配置阈值：

- lateral：`15 mm`
- depth：`25 mm`
- height：`20 mm`
- 最大公开证据年龄：`0.20 s`

只有 `ALIGNED` 才允许 CLOSE。`MISALIGNED` 立即停止；`UNCERTAIN` 保持不闭合并在超时后停止。每个 feed waypoint 也必须有新鲜、稳定的商品位移证据；遮挡/证据过期不再被解释为“商品未移动”。

## 7. retry8 前 overlay

- overlay 实现会保存 bbox 中心、3D 商品中心、预测夹持中心和左右指内缘投影，并写出三轴误差。
- 本轮没有生成合法的 retry8 pre-close overlay，因为当前现场没有形成商品/标签关联，不能为不存在的目标伪造投影。
- 当前公开画面保存为 `diagnostics/m46_p2b_retry8_admission_current_view.png`：原下层 kele 已不在原货位，画面中的上层小罐也没有被当前 `/kele/detections` 接纳。

## 8. feed 各步误差与保护

- retry6/retry7 的逐步误差见离线分析表。
- 新运行器逐 step 保存：step、EE world pose、预测 grasp center、object pose、lateral/forward/vertical error、最大商品位移。
- `ObjectDisplacementGuard` 阈值为 `25 mm`，一旦越界即锁存 `DISPLACED`，取消后续 feed 和 CLOSE。
- 若某 step 没有 `0.20 s` 内的新鲜商品证据，则不进入下一 step。

## 9. retry8 真实结果

`NOT_RUN`。

只读现场准入结果：

- `/cmd_vel`：仅 `base_command_supervisor` 一个 publisher。
- `/baseline/cmd_vel_desired`：0 publisher。
- 右臂 command：0 publisher。
- `/kele/detections`：当前为空。
- `/baseline/aruco_observations`：当前视角 5 秒内无稳定消息。
- 8 帧 slot association：`graspable=false`，projection history 为空。
- fresh live IK：`admitted=false / LIVE_ASSOCIATION_OR_PUBLIC_STATE_UNAVAILABLE`，且 `command_publishers_created=0`。
- 用 retry7 已保存公开状态做的新几何离线交叉检查五点均可达，但它不是 fresh live IK，不能用于 retry8 准入。

因此 retry8 的“稳定关联、fresh IK、ALIGNED overlay、feed 无提前推动”条件未同时成立，没有发布抓取命令。

## 10. gripper 最终反馈

- 没有 retry8 反馈。
- retry7 历史最终反馈：约 `0.0811`，接近完全闭合，失败。
- 当前只读 `/joint_states`：右夹爪约 `0.9972`，处于安全打开状态；右臂 command publisher 为 0。

## 11. GraspVerification

- retry8：未执行，禁止产生 `CONFIRMED`。
- 最新真实尝试 retry7：`FAILED / NEGATIVE_GRASP_EVIDENCE`。

## 12. CarryMonitor

- retry8：未执行。
- 最新真实尝试 retry7：`LOST / NEGATIVE_CARRY_EVIDENCE`。

## 13. kele_grasp_ready

`false`。

没有真实 `CONFIRMED + HELD`，也没有合法 retry8 准入 overlay。

## 14. 是否允许进入 P3 配送平台标定

`不允许`。

本轮在 P2b 安全停止；不得进入配送、随机场景或 M5。
