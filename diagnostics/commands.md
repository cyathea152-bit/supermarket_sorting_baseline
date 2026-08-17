# 诊断命令记录

所有命令均在尝试修复前先记录。除非另有说明，工作目录均为 `/mnt/data/4/supermarket_sorting_baseline`。

## Git 审计与备份

```sh
pwd
git status --short
git branch --show-current
git rev-parse HEAD
git log -10 --oneline
git diff --stat
git diff
git diff --cached --stat
git diff --cached
git submodule status
find . -type f \( -name "*.pt" -o -name "*.onnx" -o -name "*.engine" -o -name "*.yaml" \) -print0 | sort -z | xargs -0 sha256sum
```

此记录点尚未执行任何修复命令。

## GPU 原始状态诊断

```sh
uname -a
cat /etc/os-release
lspci -nnk
nvidia-smi
nvidia-smi -q
lsmod
ls -l /dev/nvidia*
dkms status
modinfo nvidia
cat /proc/driver/nvidia/version
dmesg -T
mokutil --sb-state
systemctl status nvidia-persistenced --no-pager
uname -r
dpkg -l | grep 'linux-headers-6.17.0-40-generic'
dpkg -l | grep -E 'nvidia-driver|nvidia-dkms|libnvidia|nvidia-container|nvidia-utils|nvidia-modprobe'
command -v nvidia-modprobe
dpkg-query -W -f='${Package} ${Version}\n' nvidia-modprobe
dpkg-query -S /usr/bin/nvidia-smi
find /proc/driver/nvidia -maxdepth 3 -type f -print
find /proc/driver/nvidia/gpus -maxdepth 2 -type f -name information -exec sed -n '1,120p' '{}' ';'
journalctl -k -b --no-pager -g 'nvidia|nouveau|NVRM|Xid|iommu' -n 250
journalctl -u nvidia-persistenced -b --no-pager -n 100
lsmod | grep -E '^nouveau'
lsmod | grep -E '^nvidia'
grep -E 'nvidia|195|507|508|509|510|511' /proc/devices
```

非特权用户执行 `dmesg -T` 被拒绝，因此改用当前用户可读取的内核 journal。

## 计划执行的低风险修复

内核驱动已经加载并占用 PCI 设备，但审计命名空间中缺少全部 NVIDIA 字符设备节点。按项目要求计划执行以下设备节点恢复，并立即复验：

```sh
sudo nvidia-modprobe -u -c=0
nvidia-smi
ls -l /dev/nvidia*
```

该执行沙箱启用了 `no_new_privs`，且无法接收交互式 sudo 密码，因此特权修复未能执行。随后也直接尝试了 `nvidia-modprobe -v -u -c=0`；命令打印版本信息，但沙箱可见的 `/dev` 没有变化。宿主软件包和服务均未修改。

## Docker 原始状态诊断

```sh
docker version
docker info
command -v nvidia-ctk
nvidia-ctk --version
dpkg -l | grep -E 'nvidia-container-toolkit|libnvidia-container'
cat /etc/docker/daemon.json
docker images
docker ps -a
```

## 官方 Client GPU 验证命令

```sh
docker run --rm --gpus all --network host supermarket_sorting:client bash -lc '
  nvidia-smi
  python3 - <<PY
import torch
print("torch_version:", torch.__version__)
print("cuda_available:", torch.cuda.is_available())
print("torch_cuda_version:", torch.version.cuda)
print("device_count:", torch.cuda.device_count())
if torch.cuda.is_available():
    print("device_name:", torch.cuda.get_device_name(0))
    x = torch.randn(1024, 1024, device="cuda")
    y = x @ x
    torch.cuda.synchronize()
    print("cuda_compute_ok:", tuple(y.shape))
PY
'
```

## 官方 Client 环境验证命令

```sh
docker run --rm --gpus all --network host supermarket_sorting:client bash -lc '
source /opt/ros/humble/setup.bash
ros2 --help
python3 --version
python3 -c "import rclpy; print(\"rclpy ok\")"
python3 -c "import cv2; print(cv2.__version__)"
python3 -c "import numpy; print(numpy.__version__)"
python3 -c "import torch; print(torch.__version__)"
python3 -c "from cv_bridge import CvBridge; print(\"cv_bridge ok\")"
env | grep -E "^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|DISPLAY|LD_LIBRARY_PATH|PYTHONPATH)="
'
```

## Server/Client ROS2 通信验证命令

在已有 Server 运行时，从临时官方 Client 容器执行：

```sh
docker run --rm --gpus all --network host supermarket_sorting:client bash -lc '
source /opt/ros/humble/setup.bash
ros2 topic list
ros2 topic info /supermarket_sorting/task -v
timeout 15s ros2 topic echo --once /supermarket_sorting/task
timeout 12s ros2 topic hz /slamware_ros_sdk_server_node/scan
timeout 12s ros2 topic hz /slamware_ros_sdk_server_node/odom
'
```

## Baseline 测试发现与执行

```sh
find . -type f \( -iname 'test*.py' -o -iname '*_test.py' -o -name pytest.ini -o -name pyproject.toml -o -name setup.cfg -o -name package.xml -o -name CMakeLists.txt \) -print
python3 -m pytest
colcon test
python3 -m unittest discover -v
docker run --rm -v /mnt/data/4/supermarket_sorting_baseline:/workspace/baseline:ro supermarket_sorting:client bash -lc 'cd /workspace/baseline; python3 -m pytest'
docker run --rm -v /mnt/data/4/supermarket_sorting_baseline:/workspace/baseline:ro supermarket_sorting:client bash -lc 'cd /workspace/baseline; colcon test'
docker run --rm -v /mnt/data/4/supermarket_sorting_baseline:/workspace/baseline:ro supermarket_sorting:client bash -lc 'cd /workspace/baseline; python3 -m unittest discover -v'
docker run --rm -v /mnt/data/4/supermarket_sorting_baseline:/workspace/baseline:ro supermarket_sorting:client bash -lc 'cd /workspace/baseline; python3 -c "from kinematics.mmk2_kdl import test; test()"'
```

## 修复尝试后与最终工作区检查

```sh
nvidia-smi
find /dev -maxdepth 2 -name 'nvidia*' -ls
find diagnostics -maxdepth 1 -type f -printf '%f %s bytes\n' | sort
git status --short
git diff --stat
git diff --cached --stat
sha256sum weights/kele.pt
```

修复尝试后，直接 `nvidia-smi` 仍只在受限审计命名空间中失败；上方 Docker GPU 检查才是成功的宿主运行时验证结果。
