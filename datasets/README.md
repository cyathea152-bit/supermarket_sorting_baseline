# YOLO 数据集制作与训练说明

环境检查时，实际运行的任务消息中 `kind` 为 `kele`，因此当前数据集只配置了
`kele` 一个类别，类别编号为 `0`。如果以后 Server 发布了其他 `kind`，应为该商品
建立单独的数据集配置，并完整使用任务消息里的原始 `kind` 字符串，不能根据商品外观
自行猜测类别名称。

## 1. 采集 RGB 图片

在已将本仓库挂载到 `/workspace/baseline` 的 ROS 2 Client 容器中运行采集节点。
每个仿真随机种子应使用独立的场景目录：

```bash
cd /workspace/baseline
source /opt/ros/humble/setup.bash
python3 tools/capture_yolo_dataset.py \
  --output datasets/raw/kele \
  --scene seed_001 \
  --interval 0.5
```

参数说明：

- `--output`：原始图片的根目录；
- `--scene`：本轮采集的场景名称，建议与 `SUPERMARKET_SEED` 对应；
- `--interval`：两次保存之间的最短时间，单位为秒；
- `--topic`：图片话题，默认是 `/head_camera/color/image_raw`；
- `--quality`：JPEG 图片质量，默认是 95。

例如，Server 分别使用下列随机种子时：

```text
SUPERMARKET_SEED=1
SUPERMARKET_SEED=2
SUPERMARKET_SEED=3
```

Client 端应依次使用：

```text
--scene seed_001
--scene seed_002
--scene seed_003
```

最终原始图片目录类似：

```text
datasets/raw/kele/
├── seed_001/
│   ├── 000001.jpg
│   └── 000002.jpg
├── seed_002/
│   └── 000001.jpg
└── seed_003/
    └── 000001.jpg
```

每个场景会自动从现有最大编号继续保存，不会覆盖已经采集的图片。建议采集：

- 300～500 张包含目标商品的有效图片；
- 50～100 张不包含目标商品的负样本；
- 不同位置、距离、朝向和遮挡程度下的目标；
- 靠近图片边缘、多个商品同时出现以及复杂背景下的目标；
- 不同相机和机器人姿态下的图片。

采集过程中需要移动相机、机器人或更换仿真场景。不要为了增加数量而保存大量几乎
完全相同的连续帧，这类图片会降低数据集的有效多样性。

使用 `Ctrl+C` 可以安全停止采集。脚本退出时会输出本次保存的图片总数。

## 2. 人工标注所有图片

将 `datasets/raw/kele/*/*.jpg` 导入 CVAT、Label Studio 或 LabelImg。创建一个名称
完全等于 `kele` 的矩形框类别，为图片中的每一个目标绘制紧密的检测框，然后导出为
Ultralytics YOLO 格式。

本项目不使用仿真内部真值，也不能自动生成虚假的检测框。

将人工审核后的数据整理为以下结构，并保留原来的场景目录：

```text
datasets/annotated/kele/
├── images/
│   ├── seed_001/000001.jpg
│   ├── seed_001/000002.jpg
│   └── seed_002/000001.jpg
└── labels/
    ├── seed_001/000001.txt
    ├── seed_001/000002.txt
    └── seed_002/000001.txt
```

每个正样本标签的格式为：

```text
0 center_x center_y width height
```

所有坐标和宽高必须归一化到 `[0, 1]`。

如果人工确认某张图片不包含目标商品，应为它创建一个同名的空 `.txt` 文件。缺少标签
文件表示该图片还没有完成审核，数据划分和训练工具会直接停止，不会擅自把它当成负样本。

## 3. 按仿真场景划分数据集

至少需要三个相互独立的场景或随机种子目录。执行：

```bash
python3 tools/split_yolo_dataset.py \
  --source datasets/annotated/kele \
  --output datasets/supermarket \
  --seed 42
```

脚本会执行以下操作：

- 检查每张图片是否有经过审核的标签；
- 检查 YOLO 标签格式和坐标范围；
- 将同一个场景的所有图片放入同一个数据子集；
- 按接近 `8:1:1` 的比例复制到训练集、验证集和测试集；
- 使用固定随机种子保证结果可以复现；
- 生成 `split_manifest.json`，记录每个子集包含的场景和图片；
- 如果目标目录已有数据则停止，防止新旧数据混在一起。

划分后的目录为：

```text
datasets/supermarket/
├── images/
│   ├── train/
│   ├── val/
│   └── test/
└── labels/
    ├── train/
    ├── val/
    └── test/
```

## 4. 训练并验证模型

当前 Client 使用 Ultralytics 8.0.196，因此默认使用与该版本兼容的
`yolov8n.pt` 作为预训练权重：

```bash
./scripts/train_yolo.sh \
  --data datasets/supermarket.yaml \
  --imgsz 640 \
  --epochs 100 \
  --batch 16 \
  --device 0
```

如果 CUDA 显存不足，先将 `--batch` 降为 `8`，仍然不足时再降为 `4`。

正式训练前，脚本会检查训练集、验证集和测试集是否都有真实图片和真实检测框。如果数据
不完整，脚本会停止，不会下载模型或启动训练。

训练成功后会生成：

```text
runs/detect/supermarket/weights/best.pt
runs/detect/supermarket/training_report.json
```

查看训练指标和测试图片预测结果，确认模型可用后，再复制权重：

```bash
cp runs/detect/supermarket/weights/best.pt weights/supermarket.pt
```

## 5. 只验证视觉检测

不要使用 `scripts/run_baseline.sh` 验证未经标定的新商品，因为该脚本还会启动抓取控制
程序。安全的做法是只启动检测节点：

```bash
source /opt/ros/humble/setup.bash
python3 -m perception.kele_detect \
  --weights /workspace/baseline/weights/supermarket.pt \
  --device cuda
```

然后检查：

```text
/kele/detections
/kele/result_image
```

本阶段继续保留 `/kele/detections` 这个 topic 名称，但每条检测结果中的类别名称会从
模型权重自身的 `model.names` 读取，必须与任务消息中的 `kind` 完全一致。
