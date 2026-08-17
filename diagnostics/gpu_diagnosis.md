# GPU、CUDA 与 Docker 诊断

日期：2026-08-07（Asia/Shanghai）

## 结论

在 Docker daemon 可见真实硬件的上下文中，宿主 GPU 栈运行正常。不需要修复驱动、DKMS、Secure Boot、软件包或容器运行时，也不需要重启。

本次审计使用的直接 Shell 位于受限用户/挂载命名空间中，其中没有映射 `/dev/nvidia*`，并启用了 `no_new_privs`。因此直接执行 `nvidia-smi` 会报告无法与驱动通信。这属于诊断上下文限制，不是宿主驱动故障：启用 GPU 的 Docker 容器使用同一宿主驱动成功完成了 CUDA 运算。

## 证据

- GPU：NVIDIA GeForce RTX 5060 Laptop GPU，PCI `10de:2d59`。
- PCI 驱动：`nvidia`；`nouveau` 未加载。
- 已加载模块：`nvidia`、`nvidia_modeset`、`nvidia_drm`、`nvidia_uvm`。
- 内核模块、固件和用户态工具版本均为 595.71.05。
- 当前 6.17.0-40 内核已有对应的 DKMS 595.71.05 构建。
- 已安装匹配的 6.17.0-40 内核头文件。
- 驱动模块已有签名；Secure Boot 虽已开启，但模块成功加载，因此不存在 Secure Boot 拒载。
- README 要求驱动 >= 570.26；当前 595.71.05 满足要求。
- 当前启动周期的内核日志中没有 `NVRM: Xid`。
- 日志中存在一次显示引擎超时和多次 `invalid head number`。它们没有影响本次 CUDA 验证；若后续出现显示不稳定，应继续监控。

## Docker 运行时

- Docker Engine 29.1.3 正常运行。
- NVIDIA Container Toolkit 1.19.1 已安装。
- `/etc/docker/daemon.json` 已定义 `nvidia` runtime。
- Docker 报告 `runc`、`io.containerd.runc.v2` 和 `nvidia` 三种 runtime。
- Docker CDI 能发现 GPU 0、GPU UUID 和 `all`。
- 验证仅使用已有本地官方镜像，未拉取或删除镜像。

因此无需执行 `nvidia-ctk runtime configure`，也无需重启 Docker。

## 官方 Client CUDA 验证

使用本地 `supermarket_sorting:client` 镜像和 `--gpus all` 执行：

```text
NVIDIA-SMI 595.71.05
Driver Version: 595.71.05
驱动报告的 CUDA Version: 13.2
torch_version: 2.7.1+cu128
cuda_available: True
torch_cuda_version: 12.8
device_count: 1
device_name: NVIDIA GeForce RTX 5060 Laptop GPU
cuda_compute_ok: (1024, 1024)
```

较新的驱动 API 向后支持镜像中的 CUDA 12.8 Runtime，不存在 driver/runtime mismatch。

## 修复操作

在 Docker 验证明确命名空间限制前，按要求尝试了低风险命令 `sudo nvidia-modprobe -u -c=0`。当前执行环境禁止 sudo 提权和交互式密码输入，因此命令未获得权限。直接运行 `nvidia-modprobe` 也无法改变该命名空间中的 `/dev`。宿主状态没有发生变化。

Docker CUDA 验证通过后，继续修复既无必要也可能引入风险。因此未重启服务、重载模块、操作软件包、更新 initramfs、重配 runtime、复位 GPU 或重启系统。

## 剩余操作

无需重启、修改 BIOS、调整 Secure Boot 或注册 MOK。用户可选择在本审计命名空间之外的普通宿主终端运行 `nvidia-smi` 作额外交叉检查；官方 Client 容器中的项目工作负载验证已经通过。
