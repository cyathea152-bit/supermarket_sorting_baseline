# 官方固定 Baseline 回归结果（修改前）

日期：2026-08-07（Asia/Shanghai）

## 启动

按 README 在官方 Client 内执行：

```sh
cd /workspace/baseline
./scripts/run_baseline.sh
```

权重加载成功：`weights/kele.pt` 在 `cuda:0` 加载。感知节点和控制节点均正常启动；没有观察到 CUDA OOM 或 Python 异常退出。

## 实际阶段

```text
START     PASS：两个节点启动
NAVIGATE  PASS：到达固定货架接近区域
DETECT    PASS：/kele/detections 输出 kele，置信度约 0.933
ALIGN     PASS：目标锁定，进入部署/creep 前置
GRASP     未完成：未进入 CLOSE
LIFT      未进入
RETREAT   未进入
HOLD      未进入
```

目标锁定示例：

```text
OBJECT=(0.924,3.218,0.909)
locked=True
```

## 停止原因

在 `CREEP` 阶段，控制器持续请求 `linear.x=0.06`，但底盘/末端在货架接触附近几乎无位移，未到达 creep 停止条件。观察窗口达到 180 秒后，向精确的 `client_task_1.py` 进程发送 SIGINT，并额外发布一次零 `/cmd_vel`。

最终 `/cmd_vel` Topic 只剩 Server 订阅者，没有残留 Baseline 发布者。该结果是“固定抓取 Baseline 回归”，不是比赛完整任务通过。

完整原始 ROS 日志见 `official_fixed_baseline.log`。
