# M0 可重复基线报告

日期：2026-08-07（Asia/Shanghai）

## 1. Git 状态和当前提交

- 分支：`v2.1`。
- HEAD：`5e11f1706c7900da7369415a34ee0db21bddeda3`（`Update README.md`）。
- 原始工作区：干净，无已暂存、未暂存或未跟踪的用户修改。
- 原始补丁和 porcelain 状态已保存；由于工作区干净，这两个文件为空。
- 当前工作区只包含本轮新增且尚未跟踪的 `diagnostics/` 目录。未修改原有项目源码或算法文件。
- `weights/kele.pt` SHA-256：
  `0ac0003bfe7a68729f76bb89c5d58cc244ab2679629f5ebda644bca368f08834`。

## 2. GPU 故障现象

审计 Shell 中直接执行 `nvidia-smi` 失败，并且看不到 `/dev/nvidia*`；但 PCI、procfs、内核模块、DKMS 和驱动服务信息均可读取。

## 3. GPU 根因

审计 Shell 位于受限命名空间中，未映射 GPU 字符设备且禁止提权。宿主机 GPU 栈实际健康，Docker daemon 和启用 GPU 的官方 Client 容器已完成实算验证。

## 4. 自动执行的修复

尝试了低风险设备节点恢复命令，但沙箱权限策略阻止了宿主修改。最终确认宿主无需修复。本轮没有修改软件包、内核、initramfs、驱动配置、Docker 配置、镜像、权重、测试数据、服务、用户已有容器或算法。

## 5. 是否需要重启或人工操作

不需要重启、修改 BIOS、关闭 Secure Boot 或注册 MOK。用户可选择在普通宿主终端中额外执行一次 `nvidia-smi`，以排除审计命名空间的设备隔离影响。

## 6. Docker GPU 验证结果

通过。Docker 29.1.3、NVIDIA runtime、CDI 设备发现和 Toolkit 1.19.1 均正常。本地官方 Client 镜像已使用 `--gpus all` 成功运行。

## 7. PyTorch CUDA 验证结果

通过。PyTorch 2.7.1+cu128 报告 CUDA 可用，可见一张 RTX 5060 Laptop GPU，并成功完成 1024×1024 CUDA 矩阵乘法。驱动 595.71.05 高于 README 要求的 570.26，支持镜像中的 CUDA 12.8 Runtime。

## 8. ROS2 通信验证结果

部分通过。官方 Client 环境的依赖检查全部通过，并能看到当前 Server 发布的所有要求 Topic；任务消息读取成功，scan 约 3.7 Hz，odom 约 23.5 Hz。两端均使用 domain 99、CycloneDDS 和 host 网络。

当前运行的 Server 使用自定义验证入口，而不是 README 中的精确官方入口。由于不应中断用户已有运行，也不宜在接近占满的 8 GiB GPU 上并发启动第二个 3DGS Server，因此尚未完成干净的官方 Server 启动验证。

## 9. Baseline 测试结果

仓库没有测试套件。测试文件数量为 0；官方 Client 中 pytest 收集 0 项、unittest 发现 0 项，且 colcon 不可用。全部 10 个 Python 文件通过 AST 语法解析。运动学 smoke 函数得到空 IK 解且没有断言，因此不计为测试通过。本报告未声称仿真任务通过。

## 10. 代码架构审计

入口脚本启动两个单线程 ROS2 节点：YOLO RGB-D 感知节点和单体式固定路线/抓取控制器。Baseline 不订阅任务 Topic 和 scan；没有 TaskManager、SemanticMap、Costmap、规划器、PathFollower、DeliveryController、命令仲裁器、看门狗或显式 SAFE_STOP。控制器直接发布 `/cmd_vel`，抓取后仅退回通道并保持夹持。RGB 回调中的同步 YOLO 推理是主要的回调延迟风险。

## 11. 新增或修改文件

仅新增 `diagnostics/`：

- `pre_codex_workspace.patch`
- `pre_codex_git_status.txt`
- `model_and_config_sha256.txt`
- `git_audit.md`
- `commands.md`
- `gpu_original_state.md`
- `gpu_diagnosis.md`
- `runtime_environment.md`
- `baseline_test_output.txt`
- `code_audit.md`
- `m0_baseline.md`

## 12. 未解决问题

1. 尚未在干净环境中验证 README 的精确官方 Server 入口。
2. 当前自定义 Server 下的 scan 频率低于文档默认值。
3. 仓库没有自动化测试。
4. 运动学 smoke 函数对示例目标返回空解。
5. 受限命名空间内无法评估直接宿主终端的 `nvidia-smi`，但 Docker 实际工作负载的 GPU 验证完全通过。
6. Baseline 缺少安全控制、任务解析、规划、随机障碍物处理和配送；本轮按要求未实现这些功能。

## 13. 下一块开始前必须满足的条件

1. 完成并有意停止当前自定义 Server，释放 GPU 显存且保留其运行记录。
2. 按 README 精确启动固定 Server 和 Client，并重复已记录的 Topic、任务消息和频率检查。
3. 在重构算法前，至少建立任务解析、状态转换、运动学、速度限制和 SAFE_STOP 语义的确定性单元测试。
4. 保留当前 HEAD、镜像 ID、权重哈希、ROS domain/RMW 和本诊断目录，作为 M0 对照点。
5. 在干净的官方 Server 基线可重复前，不开始任务调度、地图、规划、抓取或配送修改。
