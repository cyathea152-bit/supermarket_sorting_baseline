# M4.5 九类感知公开资产审计

日期：2026-08-07

## 范围与约束

只审计当前参赛者仓库和用户已经放入该仓库的公开资产；排除 diagnostics、缓存和官方 Server 源码。没有读取运行时商品真值、隐藏标签或 Server 模型。

审计扩展名包括 YOLO/PyTorch/ONNX/TensorRT 权重、常见图片、标注 JSON/XML/CSV、NumPy 数据集和 PLY/OBJ/STL/GLTF 等三维资产。

## 结果

仓库中唯一商品视觉资产为：

- `weights/kele.pt`，22,506,464 bytes；
- SHA256：`0ac0003bfe7a68729f76bb89c5d58cc244ab2679629f5ebda644bca368f08834`；
- 实际类别：`{0: kele}`。

除机器人运动学文件 `models/mmk2_head_fk.xml` 外，没有商品图片、标注、数据集或三维商品资产。

| kind | reference image | training data | 3D asset | model weight | 结论 |
|---|---:|---:|---:|---:|---|
| kele | false | false | false | true | 仅 kele.pt，可在官方 Client CUDA 推理 |
| sanmingzhi | false | false | false | false | 外部资产阻塞 |
| heweidao | false | false | false | false | 外部资产阻塞 |
| shupian | false | false | false | false | 外部资产阻塞 |
| zhijin | false | false | false | false | 外部资产阻塞 |
| maidong | false | false | false | false | 外部资产阻塞 |
| kouxiangtang | false | false | false | false | 外部资产阻塞 |
| pingguo | false | false | false | false | 外部资产阻塞 |
| chengzi | false | false | false | false | 外部资产阻塞 |

## 决策

没有足够合法素材建立 train/val，也不能输出真实混淆矩阵或逐类 precision/recall，因此不创建 `training/`，不使用重复图片或颜色/尺寸/货架位置启发式伪造九类识别。八类继续保持 `perception_available=false`、`validated=false`。
