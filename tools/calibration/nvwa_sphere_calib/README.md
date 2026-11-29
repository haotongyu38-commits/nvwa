# nvwa_sphere_calib —— 球靶联合标定（2 台深度相机 + MID360）

用**一个已知半径的球**（五色石，直径 210 mm）标定两台深度相机与一台 MID360
激光雷达之间的外参。

---

## 为什么用球，而不是棋盘格

常规"激光雷达 + 相机"标定用棋盘格，靠**精确边缘**提角点。这对 MID360 是错的：

- MID360 是**非重复花瓣扫描**，10 Hz、约 20 万点/秒摊到一个半球面上，
  2 m 处点间距是**厘米级**；
- 稀疏点根本提不出可靠的角点，误差会到厘米级甚至直接失败。

球则相反——它**没有边缘、没有朝向、视角无关**，两侧都能用"拟合"而不是"检测角点"
拿到 3D 球心。而且你三台传感器**都是 3D 传感器**，所以这件事退化成纯 3D-3D 配准：

```
同一次摆放  →  雷达给出一个 3D 球心
            →  Azure 给出同一个物理球心的 3D 坐标
            →  D455 给出同一个物理球心的 3D 坐标
多摆几次    →  多组 3D-3D 对应点  →  Kabsch 解刚体变换
```

**完全不需要像素级边缘匹配，也不需要时间同步**（采集期间球不动，各传感器
独立定位球心，三台设备时钟不一致不影响结果）。

球还有一个好处：半径已知。这把球面拟合从 4 自由度（cx,cy,cz,R）降成 3 自由度，
稀疏点云下稳定得多。

---

## 快速开始

```bash
cd /data/workspace/nvwa_sphere_calib

# 1. 先跑合成自检，确认算法与输出格式正常（不用硬件、不用 ROS）
./run.sh selftest

# 2. 起观测节点（纯 Python，不需要 colcon build）
./run.sh observer

# 3. 求解
./run.sh solve sphere_calib_observations.json --reference lidar
```

想用 `ros2 launch` / `ros2 run` 才需要构建：

```bash
./run.sh build
source install/setup.bash
ros2 launch nvwa_sphere_calib sphere_calib.launch.py
```

---

## 采集流程（这一步决定成败）

启动节点后：

```bash
# 每次摆放采一次
ros2 service call /sphere_calib_observer/capture std_srvs/srv/Trigger

# 采完落盘
ros2 service call /sphere_calib_observer/save std_srvs/srv/Trigger
```

### 要点

1. **球必须静止**。放下后等三台传感器都刷新（雷达累积 5 帧 ≈ 0.5 s），再 capture。
2. **至少 3 次**才可数学求解，**建议 10~15 次**。次数越多，留一预测误差越可信。
3. **摆放要立体分布**：不同高度、不同远近、不同左右。
   **全部摆在同一平面上解不出完整旋转**（旋转不可观）。
4. **每台传感器都要能看见球**。任何一台没检出，这次 capture 会被拒绝并打印原因——
   不要绕过它，那是数据质量问题。
5. 球的**实际半径必须和配置一致**。填错半径时拟合残差依然很小，但球心是错的
   （这是本方案最危险的失效模式，见下文）。

### 确认检测正常

节点每次 capture 会打印：

```
[lidar]: inliers=213 ratio=0.31 rmse=8.4mm σ=(6.1,5.8,14.2)mm
```

- `ratio` 太低（< 0.1）→ 球在画面里太小，或者有大量地面点混进来
- `rmse` 明显大 → 半径填错了，或者点到球的采样太集中
- `σ` 里某一轴特别大 → 那个方向对球心约束不足，换个角度摆球

RViz 里加 Marker 显示话题 `/sphere_calib_observer/markers` 可以直接看到拟合出的球。

---

## 怎么看结果

求解器输出（真实运行的样子，来自 `./run.sh selftest`，12 次摆放、4 mm 观测噪声）：

```
传感器             帧名                                RMSE  留一预测误差
--------------------------------------------------------------------------
lidar           lidar_frame                      0.0mm  (样本不足)
head            head_frame                       8.0mm  P50=9.2mm  P95=13.7mm  max=13.7mm
wrist           wrist_frame                      8.2mm  P50=9.3mm  P95=16.3mm  max=16.3mm

闭合检验（每一对独立拟合后绕一圈复合，理想 = 单位阵）
lidar → head → wrist: 平移     0.1 mm  旋转   0.00°   [OK]
```

**三个数分别是什么意思，哪个能写进验收文档：**

| 指标 | 含义 | 该不该信 |
|---|---|---|
| `RMSE` | 用同一批数据解出来的残差 | **不该**。自由度被吃掉了，系统性偏乐观 |
| **`留一预测误差`** | 拿掉一组摆放、用其余解算、预测被拿掉那组 | **该**。这才是你要写进文档的精度 |
| `闭合误差` | 三条边各自独立拟合后绕一圈复合 | **该**。三传感器独有的自检 |

**闭合检验必须是独立拟合的**。如果三个变换都从同一个参考系推导，绕一圈在代数上
恒等于单位阵，闭合误差永远是 0——那是个假自检。本包的实现里这条有专门的测试
（`test_closure_is_meaningful_not_trivially_identity`）盯着。

### 验收阈值（默认值，可用参数改）

```bash
./run.sh solve obs.json \
    --reference lidar \
    --reject-outliers 0.02 \      # 残差超 20mm 的摆放剔除
    --require-rmse-m 0.015 \      # 成对 RMSE 上限 15mm
    --require-closure-m 0.02      # 闭合误差上限 20mm
```

超阈时退出码非 0，可以直接接进 CI。

---

## ⚠️ 如果某台相机装在会动的关节上

本工具算出的 `T_wrist←lidar` **只在采集时那个姿态下成立**。正确做法二选一：

- **(a)** 把腕部摆到**实际工作姿态**标定，之后每帧用运动学正解把 wrist 变换到
  base——这要求 URDF 里有完整手臂链；
- **(b)** 标定**相机↔末端连杆**（`T_wrist_link←d455`，这个才是常数），
  手眼部分另做。

**手眼标定必须有时间同步，本包不支持。** 静态法不需要，是因为球不动、
各传感器独立定位；一旦靠运动求约束，三台设备时钟不同步就会直接毁掉结果。

---

## 本包刻意不做的事

1. **不猜球半径**。半径必须由调用方给。
2. **不猜外参初值**，不自动搜索。
3. **检测失败就报失败**，绝不返回一个凑出来的球心。
4. **不估计尺度**（`kabsch(with_scale=True)` 存在但默认关闭）。所有传感器都是米、
   都是真实几何，`scale` 明显偏离 1 说明数据有问题，而不是"该乘个系数"。
5. **不做实机验证的自动宣告**。求解器打印的 PASS 只代表几何自洽，
   不等于动作精度达标。

---

## 文件结构

```
nvwa_sphere_calib/
├── nvwa_sphere_calib/
│   ├── sphere_fit.py       核心数学（RANSAC 定半径球拟合 / Kabsch / 闭合误差），无 ROS 依赖
│   ├── observer_node.py    ROS 观测节点：订阅传感器 → 检球 → 落 JSON
│   ├── solve.py            离线求解器：JSON → 外参 + 精度报告
│   └── selftest.py         合成自检：造真值场景 → 跑完整链路 → 与真值比对
├── config/sphere_calib.yaml  传感器清单（换话题/换 frame 只改这里）
├── launch/sphere_calib.launch.py
├── test/
│   ├── test_sphere_fit.py    核心数学（11 个，无需 ROS）
│   ├── test_solve.py         求解器端到端（7 个，无需 ROS）
│   └── test_ros_messages.py  深度图/点云解析（10 个，需 source ROS）
└── run.sh                    一键入口
```

`sphere_fit.py` 不依赖 ROS，可以单独 import 用在别处（比如你自己的验收脚本）。

---

## 输出格式

```yaml
schema: nvwa_sphere_calib/result/1
reference_sensor: lidar
transforms:
  head:
    parent_frame: front_mid360
    child_frame: azure_color_optical_frame
    translation: [x, y, z]          # 米
    rotation: [x, y, z, w]          # 四元数，ROS/tf2 的 xyzw 顺序
    scale: 1.000
    rmse_m: 0.008
    loo_p95_m: 0.0137               # ← 这个才是验收用的精度
    samples: 12
acceptance:
  passed: true
note: translation/rotation 表示 T_parent←child：把 child 系下的点变到 parent 系。
```

可以直接填进 `tf2_ros` 的 static_transform_publisher，或者写进 URDF。

---

## 已知限制

- **只做静态标定**。运动中的手眼标定不支持（见上一节）。
- **不验证时间同步**。静态法不需要它，但也不提供"时钟是否同步"的判断。
- **深度相机只看到半球**。半球完全约束球心，但点分布集中会放大噪声——
  所以必须看 `σ`，不能只看 `rmse`。
- **球被遮挡或贴墙时结果会偏**。球周围留出至少一个球径的空隙。
- 合成自检通过**只证明算法与 IO 格式正确**，不证明你的传感器噪声就是这个量级。
  真机精度以 `留一预测误差` 为准。
