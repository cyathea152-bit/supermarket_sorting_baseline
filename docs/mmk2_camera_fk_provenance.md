# MMK2 相机运动学公开来源

## 公开来源

- 仓库：`DISCOVER-Robotics/xmartev_material_detection`
- 地址：`https://github.com/DISCOVER-Robotics/xmartev_material_detection`
- 分支：`main`
- 固定提交：`382947967072c3a8197746bbd22a704acca4332a`
- 核验日期：2026-08-13（Asia/Shanghai）

参考文件及 SHA256：

| 文件 | SHA256 |
| --- | --- |
| `README.md` | `1bd909f3b032d4e380aba95098b39a2d7ba74e0f143534c23b4b625bf681d94f` |
| `models/mjcf/mmk2/mmk2.xml` | `77daac5582d81e4ab82e1181b315b8ac225d9e3f9bf2ff7bc9a42465af890320` |
| `models/mjcf/mmk2/head.xml` | `9ceeff39ad9364405b0830965481c1a400eff9530817a9dffd0c608594b997de` |
| `models/mjcf/mmk2/mmk2_dependencies.xml` | `ba32a6560792322453be5d5d8e3075159699ebeac285a1f177b5428b0b1e1b60` |
| `models/mjcf/xmartev_task_1.xml` | `d52846f902c3419902e80b31d44f1fb11783d58d1acf788b970be39eecddcff2` |

审计参考文件只下载到 `/tmp`，未复制或提交第三方 XML。

## 平台与接口上下文

公开 README 将该仓库描述为 XMARTEV 机器人控制系统及 Material Detection
Client/Server 开发资料，并明确列出 MMK2 的以下公开接口：

- `/head_camera/color/image_raw`
- `/head_camera/aligned_depth_to_color/image_raw`
- 两个对应的 `CameraInfo` topic
- `/joint_states`
- 头部、升降柱、双臂和底盘控制 topic

README 中的 17 个关节名称及顺序与当前公开环境完全一致。README 使用
`/odom`，当前 supermarket 环境使用
`/slamware_ros_sdk_server_node/odom`；base-relative 相机 FK 不使用 odom，
因此该封装差异不影响 `T_base_camera`。

## 固定几何对应

本地最小 FK 模型为 `models/mmk2_head_fk.xml`。公开完整模型通过
`models/mjcf/xmartev_task_1.xml` 挂载自由关节并 include `mmk2/mmk2.xml`；
`mmk2.xml` 再 include `head.xml`，形成完整链：

```text
base_link
  -> agv_link
  -> slide_link / slide_joint
  -> head_yaw_link / head_yaw_joint
  -> head_pitch_link / head_pitch_joint
  -> camera mount
  -> head_cam
  -> headeye optical site
```

公开 `agv_link` 位于 `+0.02371 m`，其 `base_link` site 位于
`-0.02371 m`，所以完整模型的 `base_link` 与外层 MMK2 body 原点重合。
本地最小模型以同一原点作为 freejoint/base 输入。

| 参数组 | 本地值 | 公开值 | 平移误差 | 旋转误差 | 结果 |
| --- | --- | --- | ---: | ---: | --- |
| Base/AGV | `agv_link pos="0.02371 0 0"` | 同值；另有 `base_link pos="-0.02371 0 0"` | `0 m` | `0 rad` | PASS |
| Slide | `pos="0 0 1.311"`, axis `0 0 -1` | 同值 | `0 m` | `0 rad` | PASS |
| Head yaw | `pos="0.18375 0 0.023"`, euler `0 0 1.5708`, axis `0 0 1` | 同值 | `0 m` | `0 rad` | PASS |
| Head pitch | `pos="0.00099952 0.000031059 0.058"`, quat `0.5 -0.5 0.5 -0.5`, axis `0 0 -1` | `3.1059e-05` 为等值表示，其余相同 | `0 m` | `0 rad` | PASS |
| Camera mount | `pos="0.0755 -0.1855 0"`, quat `0 0.70711 0 -0.70711` | 同值 | `0 m` | `0 rad` | PASS |
| Head camera | `pos="-0.035 0 0"`, euler `-0.33 0 0` | 同值 | `0 m` | `0 rad` | PASS |
| Optical site | `headeye euler="3.1416 0 0"` | 同值 | `0 m` | `0 rad` | PASS |

旋转误差按等价旋转矩阵的角距离定义，而不是文本或四元数符号比较。
本表所有旋转文本和数值相同，因此角距离为零。

## 动态输入

`T_base_camera` 只接受 `/joint_states` 中公开发布的：

- `slide_joint`
- `head_yaw_joint`
- `head_pitch_joint`

缺失、非有限值或重复关节名称均视为无效输入，不允许自动填零。
odom 只在需要 `T_odom_camera` 时参与；不属于 base-relative FK 输入。

## 禁止来源审计

本来源核验和客户端 FK 不使用：

- 比赛 Server 源码或镜像内机器人模型
- Server 运行时 body/site pose
- 隐藏 MuJoCo qpos
- 隐藏相机真值
- 商品坐标或场景真值

结论：本地 `mmk2_head_fk.xml` 是公开 MMK2 完整模型的相机链最小裁剪，
固定几何和 optical 旋转均可追溯到上述公开 commit。
