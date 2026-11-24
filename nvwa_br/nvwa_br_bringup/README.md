# nvwa_br_bringup

> 女娲补天 BR 视觉栈的**一键启动与参数中心**：launch 文件、`vision.yaml`、标定/调试脚本占位。
> 目标是**松耦合**：算法包只管算法，场景差异（相机话题、队伍颜色、外参、阈值）全部收在这里。

---

## 1. 包定位

| 层级 | 说明 |
|---|---|
| 编排层 | 把感知节点按场景组合启动，集中管理参数 |
| 上游 | `nvwa_br_detector`、`nvwa_devtools` |
| 下游 | 无（终端用户入口） |

## 2. 职责边界

|  做 |  不做 |
|---|---|
| 提供 launch 与参数文件 | 实现任何算法 |
| 集中管理相机话题名、外参、阈值 | 启动运动/导航/下位机节点 |
| 放标定与调试脚本入口 | 偷偷把动作链塞进同一次启动 |

**为什么 launch 里只有感知节点**：如果视觉的启动文件里同时起了导航或动作节点，
"视觉其实在驱动动作"这件事就看不出来了，边界会被慢慢侵蚀。

## 3. 目录结构

```text
nvwa_br_bringup/
├── launch/
│   ├── meic_vision.launch.py     # 真机：感知节点一键启动（team / odom / 话题 / 频率可覆盖）
│   └── sim.launch.py             # 仿真：话题名对准 Gazebo/MuJoCo（`/nuwa/br/camera/*`）
├── config/
│   └── vision.yaml               #  全部可调参数（外参、阈值、槽位、视角、节拍）
├── nvwa_br_bringup/          # 现场工具（注册成 console_scripts）
│   ├── script_util.py            # 共用：延迟导入 ROS、单键输入、写 *.suggest.yaml
│   ├── calib_intrinsics.py       # 内参标定 / 校验
│   ├── calib_extrinsics.py       # 头部相机外参标定
│   ├── calib_color.py            # 色度阈值 + 面级判据验证
│   └── collect_dataset.py        # 数据集采集
├── resource/nvwa_br_bringup
├── package.xml
└── setup.py
```

## 4. `config/vision.yaml` 是什么

整个视觉栈**唯一的参数文件**。分成七段：

| 段 | 内容 | 谁用 |
|---|---|---|
| `frames` / `extrinsics` | 帧名、头部相机静态外参（` 必须实测标定`） | detector |
| `camera` | 各相机话题、出厂内参（**运行时被 `camera_info` 覆盖**）、色度与面级判据 | core |
| `point_cloud` | ROI、地面剔除、体素（` 必须 ≤ 塔顶边长/10`）、离群点 | core |
| `scheme.operators` | 六个算子的门限 | core |
| `scheme.view` | 视角规划：臂展、间隙、候选方位/距离、代价权重 | core |
| `scheme.budget` | 节拍账的速度与耗时（` 全部需真机实测替换`） | core |
| `world_slots` / `towers` | BR 可观测的槽位、建塔处（含 `level` / `public`） | core |

**规则常量不在这个文件里**：`350` / `200` / `Ø180` / `500` / `900` / `180 s` 一律来自
`nvwa_facts/rules.py`（带条号）。`VisionConfig.validate()` 会拒绝与规则矛盾的配置。

配置路径的**四级回退**（`nvwa_facts.config.resolve_config_path`）：

```
① 显式 --config / ROS 参数 config_path
② 环境变量 MEIC_VISION_CONFIG
③ ament 安装后的 share/nvwa_br_bringup/config/vision.yaml    真机上的正常情况
④ 源码树 src/action/bringup/nvwa_br_bringup/config/vision.yaml  开发/离线跑测试
```

## 5. 用法

```bash
source install/setup.bash

# 最常用：本队红色
ros2 launch nvwa_br_bringup meic_vision.launch.py team:=red

# 换队伍 / 换里程计话题 / 换配置文件
ros2 launch nvwa_br_bringup meic_vision.launch.py \
    team:=blue odom_topic:=/br/odom config_path:=/data/calib/vision_2026.yaml

# 调试：发 JSON 旁路话题
ros2 launch nvwa_br_bringup meic_vision.launch.py publish_json:=true
```

启动后应能看到：

```
ros2 topic list | grep /nuwa/vision
  /nuwa/vision/blocks        /nuwa/vision/towers
  /nuwa/vision/world_state   /nuwa/vision/events
  /nuwa/vision/request_scan  (服务)
```

## 6. 四个现场工具

```bash
ros2 run nvwa_br_bringup calib_intrinsics --verify-only   # 内参校验（30 秒，最常用）
ros2 run nvwa_br_bringup calib_intrinsics --pattern 8x5 --square-size 0.025
ros2 run nvwa_br_bringup calib_extrinsics --tag-size 0.08 --expected-height 1.28
ros2 run nvwa_br_bringup calib_color --red a.png --blue b.png --mixed c.png --background d.png
ros2 run nvwa_br_bringup collect_dataset --duration 60 --rate 2.0 --note "L1 传递区"
```

设计要点：

* **算法在 `nvwa_facts/src/calibration.cpp`（纯函数）**，现场工具只负责取数据与打印，
  因此标定逻辑可以离线单测（`nvwa_facts/test/test_calibration.cpp`，21 个用例）；
* 标定结果**不直接改** `vision.yaml`，而是写 `*.suggest.yaml` 旁挂文件，人工核对后再合并；
* 外参标定只自证"多帧是否一致"，**不假装验证板的摆放**——摆放误差会原样进入结果，
  脚本会把"你声明的板位姿"打印出来让你核对。

完整流程、判据与常见错误见 [`docs/calibration.md`](../../../../../docs/calibration.md)。

## 7. 现场标定清单（都是  项）

| 项 | 存放位置 | 说明 |
|---|---|---|
| 相机内参 | 无需手填 | 由 `camera_info` 覆盖；但仍建议确认话题存在 |
| 头部相机外参 | `extrinsics.head_camera_to_base` | 静态，一次标定；**装完升降/换支架必须重标** |
| 手眼外参（腕部） | 不写死 | 运行时查 `base_link…wrist_camera_link`；只需保证 URDF/TF 正确 |
| 颜色阈值 | `camera.chromaticity` + `camera.face` | 锁曝光、锁白平衡；**`pure_dominance` 不要为了"容易通过"调低** |
| 建塔处坐标 | `towers[].center_map` | 只用于"走近哪个塔位"；抓取/叠放一律用当帧相对测量 |
| 节拍参数 | `scheme.budget` | 实测后重跑 `--budget` 才是可用于决策的账 |

装完先跑一遍：

```bash
ros2 run nvwa_devtools meic_vision_cli --selftest   # 规则/配置/后端一致性
ros2 run nvwa_devtools meic_vision_profile          # 20 Hz 预算门禁
```

## 8. 依赖

| 类型 | 依赖 |
|---|---|
| 包内 | `nvwa_facts`、`nvwa_br_detector`、`nvwa_devtools` |
| ROS | `launch`、`launch_ros`、`rclcpp`、`sensor_msgs`、`nav_msgs`、`tf2_ros` |
| C++ | `yaml-cpp`、OpenCV（标定/图像工具） |
