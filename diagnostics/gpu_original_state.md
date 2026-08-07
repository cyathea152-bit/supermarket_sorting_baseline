# GPU 原始状态

修复前采集时间：2026-08-07（Asia/Shanghai）。

## 平台

```text
Linux mj-OMEN-Gaming-Laptop-16-am0xxx 6.17.0-40-generic #40~24.04.1-Ubuntu SMP PREEMPT_DYNAMIC Tue Jun 23 16:48:12 UTC 2 x86_64 GNU/Linux
Ubuntu 24.04.2 LTS (Noble Numbat)
SecureBoot enabled
```

## PCI 和内核驱动

```text
01:00.0 VGA compatible controller: NVIDIA Corporation Device [10de:2d59] (rev a1)
    DeviceName: NVIDIA Graphics Device
    Kernel driver in use: nvidia
    Kernel modules: nvidiafb, nouveau, nvidia_drm, nvidia

Model: NVIDIA GeForce RTX 5060 Laptop GPU
GPU UUID: GPU-d728895c-d30e-af0f-c6f1-92888e703d01
Bus Location: 0000:01:00.0
Device Minor: 0
GPU Firmware: 595.71.05
GPU Excluded: No
```

已加载 `nvidia`、`nvidia_modeset`、`nvidia_drm` 和 `nvidia_uvm`；`nouveau` 未加载。NVIDIA 模块已有签名，并在 Secure Boot 开启时成功加载。

## 直接 Shell 中的现象

```text
$ nvidia-smi
NVIDIA-SMI has failed because it couldn't communicate with the NVIDIA driver.

$ nvidia-smi -q
NVIDIA-SMI has failed because it couldn't communicate with the NVIDIA driver.

$ ls -l /dev/nvidia*
no matches found: /dev/nvidia*
```

内核已注册 NVIDIA 字符设备主设备号 195 和 506-510，但受限审计命名空间中看不到对应的 `/dev/nvidia*` 节点。

## 软件包与 DKMS 一致性

```text
nvidia/595.71.05, 6.17.0-40-generic, x86_64: installed
nvidia-driver-595-open 595.71.05-0ubuntu0.24.04.1
nvidia-dkms-595-open 595.71.05-0ubuntu0.24.04.1
nvidia-utils-595 595.71.05-0ubuntu0.24.04.1
libnvidia-compute-595 595.71.05-0ubuntu0.24.04.1
nvidia-container-toolkit 1.19.1-1
nvidia-modprobe 535.54.03-1
linux-headers-6.17.0-40-generic installed
```

内核模块和用户态驱动均为 595.71.05。单独的 `nvidia-modprobe` 工具版本较旧，但它仅负责辅助创建设备节点；没有发现驱动库版本不一致。

## 内核日志

当前启动周期未发现 `NVRM: Xid`。日志中有 2026-08-06 16:33:20 的显示引擎超时，以及 20:15:37 的多条 `invalid head number`。这些并非 Xid，作为辅助证据保留。

`nvidia-persistenced` 处于 active 状态，并成功注册 GPU 0000:01:00.0。
