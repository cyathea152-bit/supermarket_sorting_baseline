# M4.5 外部视觉资产阻塞

完整九类 M5 能力目前被外部视觉资产阻塞。

以下八类均同时缺少可审计的模型权重、训练/验证图片和标注；仓库中也没有可合法用于合成训练的商品参考图或三维资产：

- sanmingzhi
- heweidao
- shupian
- zhijin
- maidong
- kouxiangtang
- pingguo
- chengzi

因此：

- `nine_class_perception_ready=false`；
- 八类 `perception_available=false`、`perception_validated=false`；
- 八类抓取 Profile 继续为 `UNTESTED` 且禁用；
- 不以颜色、大小、ArUco ID、货架层或 product/target ID 代替类别模型。

解除阻塞至少需要每类合法来源的代表性训练/验证图片、实例级标注和独立验证集，或官方/用户提供的可审计模型权重。
