# TF / frame 审计：R7 与 R8 的 frame 清单、冒用车体帧核查、外参来源与新工程命名规范

> **摘要**：R7/R8 共出现 **17 个 frame 名**，其中 **`rgb_camera_link` / `depth_camera_link` 是光学系却无 `_optical` 后缀**
> （k4a 驱动明确做了 `ros_camera_rotation`），这是「相机帧冒充车体帧」的结构性土壤。
> 「相机帧冒充车体帧」在 R7 里**确曾发生且已被修**（`docs/audit/review_round2.md:192-212`），
> 但**残余风险仍在**：R7 无 URDF、`head_camera_to_base` 是硬编码占位、`servo.yaml` 的 `camera_mount` 为 `declared:false` 且 `origin:""` ⇒
> **相机-车体外参 = NOT_VERIFIED（无任何实测产物）**。

---

## 0. 证据头

| 项 | 值 |
| --- | --- |
| R7 HEAD / 未提交 | `7b176a05ff46d915628787916b7c2a8ff8da147c`（`integration/w1`）/ **196** 条 |
| R8 HEAD / 未提交 | `716dd040354c08a015f662d145b7059a557ed2c8` / **8** 条 |
| 旧导航 `nuwa_robotics`（pb2025 子仓） | `/data/workspace/nuwa_robotics/third_party/pb2025_ws/src/pb2025_sentry_nav/` |
| 审计时间 | 2026-11-23T18:37:26+08:00 |
| 审计方式 | 只读；frame 清单用 `grep -rn "frame_id\|_frame\""` 全仓扫描后人工归类（已排除 `build/`、`install/`、`log/`） |

---

## 1. R7 / R8 出现的全部 frame 名

### 1.1 主表

`是否有歧义` 一栏的判定标准：**同名 frame 有多个发布者 / 发布者的名字与语义不符 / 有代码把它当作用途不同的坐标系**，任一条成立即记「有」。

| # | frame 名 | 出现在哪（文件:行） | 语义 | 谁发布 | 是否有歧义 |
| --- | --- | --- | --- | --- | --- |
| 1 | `base_link` | `meic_vision_bringup/config/vision.yaml:18`（`base: base_link`）；`meic_vision_common/config.hpp:349`；`types.hpp:277,312,339,366,446`；`detector/convert.hpp:131`；`core/tower_affiliation.cpp:11`；`core/cuboid.cpp:560,698,1014`；`node.cpp:2184` | 车体 | **R7 仓库内没有任何节点发布它**；台架上由 `tools/start_vision.sh:338-339` 的 `static_transform_publisher` 发布 `base_link → camera_base` | **有**：① 生产环境期望它来自 URDF，而 R7 无 URDF（见 §2.3）；② 台架脚本发的是**占位**外参，导致所有 `base_link` 标签的数值实际不在 `base_link` |
| 2 | `camera_base` | `drivers/azure_kinect_ros_driver/include/.../k4a_calibration_transform_data.h:52`（默认值）；`k4a_calibration_transform_data.cpp:214-215`（发布）；`tools/start_vision.sh:340`（`--child-frame-id camera_base`） | 驱动 URDF 的"相机底座" | 驱动：`publishDepthToBaseTf()` | **有**：它是给 URDF 画图用的"cosmetic"帧（`k4a_calibration_transform_data.cpp:210,241,248` 三处注释），轴向非 REP-103（本轮计算见 §2.4） |
| 3 | `depth_camera_link` | `k4a_calibration_transform_data.h:54`；`k4a_ros_device.cpp:959,991,1124,1235`；`k4a_calibration_transform_data.cpp:215,261` | **深度光学系**（x右/y下/z前） | 驱动：`camera_info.header.frame_id` + `publishDepthToBaseTf` 的 child + 静态 TF | **有（核心缺陷）**：名字是 `_link`（REP-103 体坐标系后缀），实际是光学系。全仓 `grep -i optical` 在驱动内 **0 命中**，没有任何地方提示读者这是光轴系 |
| 4 | `rgb_camera_link` | `k4a_calibration_transform_data.h:53`；`k4a_ros_device.cpp:1021,1071,1096`；`k4a_calibration_transform_data.cpp:180,313`；`tools/start_vision.sh:56`（`HEAD_FRAME=rgb_camera_link`）；R8 `raw/sessions/*/camera_info.yaml:3,58`（实测记录） | **彩色光学系** | 驱动 | **有（核心缺陷）**：同 #3。且它被 R7 当作"头部相机帧"整链路使用，`head_frame_` 就是这个字符串 |
| 5 | `imu_link` | `k4a_calibration_transform_data.h:55`；`k4a_ros_device.cpp:740`；`k4a_calibration_transform_data.cpp:203` | IMU | 驱动 | 无（本仓库不使用 IMU） |
| 6 | `camera_body` | `drivers/.../urdf/azure_kinect.urdf.xacro:21,53` | URDF 外形 | 驱动 launch 里 `robot_state_publisher`（`driver.launch.py:37-44`） | 无（纯可视化） |
| 7 | `camera_visor` | `urdf/azure_kinect.urdf.xacro:41,59` | URDF 外形 | 同上 | 无（纯可视化） |
| 8 | `head_camera_link` | `vision.yaml:19`（`head_camera: head_camera_link`）；`config.hpp:350`；`preprocess.hpp:201`；`meic_vision_bringup/include/.../collect_dataset.hpp:46`；`node.cpp:1022,1110`（注释） | "头部相机" —— 语义上像是**车体固定相机支架** | **无任何节点发布** | **有**：与 #4 是两个名字指同一物理相机；`vision.yaml:19` 的默认值与驱动实发的 `rgb_camera_link` 不一致，`start_vision.sh:56` 必须用 `--head-frame rgb_camera_link` 覆盖才不整帧被拒 |
| 9 | `wrist_camera_link` | `vision.yaml:20`；`config.hpp:351`；`common/tf.hpp:7`（注释里的动态链 `base_link→arm_base→ee_link→wrist_camera_link`） | 腕部相机 | **无任何节点发布**（R7 无 URDF、无手眼 TF 广播） | **有**：`tf.hpp:7-9` 要求它"必须运行时向 tf2 查询"，但仓库内没有任何东西提供这条链 ⇒ 腕部路径在生产中必然 `TF_UNAVAILABLE` |
| 10 | `lidar_link` | `vision.yaml:21` | 雷达 | 无（该 yaml 行注释写明"本包不使用"） | 无 |
| 11 | `camera_optical_frame` | `meic_vision_common/camera_frame.hpp:34`（`kCameraOpticalFrame`）；`servo/src/pose_transform.cpp:29,85`；`servo/src/servo_node.cpp:748,808,892`；`servo/include/pose_transform.hpp:57` | 光轴系（OpenCV `solvePnP` 原生输出） | **无节点发布（纯字符串标签）** | **无（唯一语义明确的 frame）**——正因为语义明确，它才是"没转成功时唯一诚实的标签"。但它**不等于**驱动发的 `rgb_camera_link`，两者轴向相同、名字不同，`tf2` 里查不到 `camera_optical_frame` |
| 12 | `camera_color_optical_frame` | `detector/src/replay.cpp:790,811`；`detector/src/debug_view.cpp:2539,2540,2547,2563,2564` | RealSense 风格光轴系 | 无 | **有**：Azure Kinect 驱动**从不发**这个帧名（驱动只有 `rgb_camera_link`）。`replay.cpp:811` 还把它当作 `camera_info` 解析失败时的**默认值**，等于给离线回放塞进一个不存在的帧名 |
| 13 | `head_camera_optical_frame` | `meic_vision_bringup/test/test_dataset_layout.cpp:99`（仅测试） | 头部光轴系 | 无 | 无（测试夹具） |
| 14 | `stone_optical` | `tools/test_stone_ros.py:3,57,74,98` | 测试用假帧 | 测试脚本自建 | 无（仅台架工具，但它把 `head_frame` 换成 `stone_optical`，是"帧名做参数"的正面例子） |
| 15 | `map` | `detector/config/detector_params.yaml:22`；`node.cpp:1030,1075`；`node.cpp:3050-3060`（`map_point_to_base`） | 全局地图 | **无**（R7 内没有定位栈） | **有**：`map → base_link` 在 R7 中无提供者，`node.cpp:987` 的启动检查会永远 `tf_map_ready=false`，`SLOT`/`HOLE`/`BALL` 类事实永远不可用（`docs/camera_onboarding.md:243`） |
| 16 | `odom` | `meic_vision_bringup/include/.../fake_odom.hpp:23`；`fake_odom_main.cpp:84`；`detector/src/debug_view.cpp:2323`；`devtools/demo.cpp:178` | 里程计 | `meic_vision_bringup/fake_odom`（台架假里程计，`start_vision.sh` 步骤 2） | 无（但注意：**它只发 `Odometry`，不发 `odom→base_link` 的 TF**，两者是不同的东西，`tf2` 里 `odom` 帧仍不存在） |
| 17 | `gimbal_yaw` / `gimbal_yaw_fake` | `nuwa_robotics/third_party/pb2025_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml:157-158`（及 `simulation/nav2_params.yaml:154-155`）；`fake_vel_transform/src/fake_vel_transform.cpp:31-32`（参数默认值） | 云台偏航 / 伪偏航 | `fake_vel_transform`（TF：`gimbal_yaw → gimbal_yaw_fake`，`fake_vel_transform.cpp:136-146`） | **有**：`gimbal_yaw` 是**速度参考系**，被 `controller_server`/`behavior_server`（`nav2_params.yaml:541` `robot_base_frame: gimbal_yaw_fake`）当作车体帧用，而它与真正的底盘系 `base_footprint`（`nav2_params.yaml:174`）不是一个东西 |

### 1.2 R8 的 frame（只有两个，且都是从驱动原样记录的）

| frame 名 | 出现在哪 | 语义 | 谁发布 | 歧义 |
| --- | --- | --- | --- | --- |
| `rgb_camera_link` | `r8/raw/sessions/S01_R_001/camera_info.yaml:3,58`、`S03_TOP_001` 同；`r8/capture/capture_rgbd.py:363`（落盘 `frame_id` 字段） | 彩色光学系 | Azure Kinect 驱动 | 同 #4（R8 只**记录**不消费，因此没有把它当车体帧的机会） |
| `depth_camera_link` | 同上（`camera_info.yaml` 的 depth 段） | 深度光学系 | 同上 | 同 #3 |

> R8 **完全没有**车体帧、`map`、`odom`：`grep -rn "frame_id" r8/**/*.py r8/**/*.yaml` 只命中上面两个名字加
> `capture_rgbd.py:363`。R8 的位置全部是"相机光学系下的塔位姿 + `tower_frame_source` 枚举"
> （`r8/docs/reference_frame.md:29-38`：`TABLE_EDGE` / `MAP` / `JIG` / `UNKNOWN`）。**这是新工程应当继承的正确做法**：
> 没有 `map→base_link` 就说 `UNKNOWN`，不编造。

---

## 2. 两件重点核实

### 2.1 ① 是否存在「用相机帧冒充车体帧」的代码？

#### 结论：**历史上确实存在，且是本仓库最严重的一类缺陷；当前主干已修，但"名字层面的同类风险"仍在。**
状态：`MIGRATED`（已在新接口下）、**未在实车验证**（`NOT_VERIFIED`）。

#### 2.1.1 曾经发生的缺陷（有文档级证据）

`nvwa_vision/docs/audit/review_round2.md:190-212` 明确记录，改造前 `meic_vision_servo` 做了三件自相矛盾的事：

| 位置 | 数值实际是 | 文档声称 | `frame_id` 写的是什么（错误来源） |
| --- | --- | --- | --- |
| `RelativeTargetPose.x_m/y_m`（改造前） | 光轴 x/y（**右/下**） | x 前 / y 左 | `camera_head_link` |
| `LogoPoseStatus.x_m/y_m/z_m` | 光轴 x/y/z | x 右 / y 下 / z 前（**正确**） | `camera_head_link`（**错**） |
| `LogoOffset`（像素量） | 像素 | — | `camera_head_link` |

原文（`review_round2.md:198-201`）：

> **额外事实**：仓库里**没有任何 URDF / xacro / TF 广播**。`camera_head_link`、`base_link`、
> `camera_optical_frame` 都只是字符串，没有一棵 TF 树。

即：**数值是光学系的（x右/y下/z前），标签是车体相机支架的（`camera_head_link`），且这个标签在 tf2 里根本不存在。**
下游拿到 `frame_id="camera_head_link"` 再按"x向前"解释，位姿就整体错 90°+原点偏移。
这正是 AGENTS.md「`<cam>_optical_frame` **禁止**把它当车体帧用（R7 有过这个 bug）」所指的那一条。

#### 2.1.2 修复方式（代码级证据）

`meic_vision_common/camera_frame.hpp`（新增，R3.1）把两件事拆开成编译期契约：

| 机制 | 位置 | 作用 |
| --- | --- | --- |
| `kCameraOpticalFrame = "camera_optical_frame"` / `kRobotBaseFrame = "base_link"` | `camera_frame.hpp:34-35` | 两个名字不再混用 |
| `CameraExtrinsic.usable()` 要求 `measured==true` **且**六自由度齐全 **且** `origin` 非空 | `camera_frame.hpp:28-31,50-62` | "只靠 yaw/pitch 就说位姿已在 base_link"被结构性禁止 |
| `camera_point_to_base()` 不可用时返回**全 NaN** | `camera_frame.hpp:74-75` | 不退回"旋转一下就当车体系" |
| `pose_frame_id(extrinsic)`：可用→`base_link`，不可用→`camera_optical_frame` | `camera_frame.hpp:89-90`，实现 `camera_frame.cpp:166` | **数值与标签同源**，这是本条缺陷的根治点 |
| `make_extrinsic()`：`declared=true` 但 `origin` 为空 → 不可用 | `camera_frame.hpp:111-113` | 外参必须可追溯 |

消费侧（感知节点）**不再自己做外参**，改为按采集时刻查 TF，查不到就拒绝：

| 位置 | 行为 |
| --- | --- |
| `node.cpp:3004-3048` `base_points()` | `lookup(base_frame_, camera_frame, slot->stamp_s)`，失败返回 `nullopt`（不产出假点云） |
| `node.cpp:3014-3020` | `slot->frame_id != camera_frame` 时 `RCLCPP_ERROR` + 拒绝，注释写明"把相机系投影公式套在别的系的点云上，位姿会整体错 1.3 m 且没有报错" |
| `node.cpp:3091` | `common::tf::require_frame(depth.frame_id, head_frame_, "深度图")` |
| `node.cpp:3354-3361` | 带 stamp 的 TF 失败**不回退静态外参**（注释："回退会凭空造位姿"） |
| `node.cpp:3372-3391` `static_fallback()` | 只对 `base_link ← head_frame_` 生效，且**只警告一次**；腕部永不回退 |
| `tf.cpp:238-246` `require_frame()` | 实现是**字符串相等**断言（`actual != expected` 抛 `FrameMismatch`），错误信息里直接写"点云/位姿必须由上游统一转到 base_link" |

#### 2.1.3 现阶段**仍然存在**的三处"名字层面"风险（不是"已修"）

| 风险 | 证据 | 为什么仍是风险 |
| --- | --- | --- |
| **R1** `require_frame()` 只比字符串，不比语义 | `tf.cpp:241` | `head_frame_` 的值是 `rgb_camera_link`，而它是**光学系**。断言"深度帧名 == rgb_camera_link"永远通过，因为它本来就是光学系。**这套检查无法区分"光学系"和"体坐标系"**，只能防"接错相机"，防不了"用错系" |
| **R2** 驱动帧名不带 `_optical` | `k4a_calibration_transform_data.h:53-54`；驱动内 `grep -i optical` **0 命中** | 读者从名字看不出来。任何把 `rgb_camera_link` 当作"车体相机支架"来用（例如直接写 `pitch=0` 的静态外参）的新代码，都会重犯 R3.1 的错 |
| **R3** 硬编码 `camera_color_optical_frame` | `replay.cpp:790,811`；`debug_view.cpp:2539-2540,2547,2563,2564` | 这个帧名**在 Azure Kinect 链路上不存在**。`replay.cpp:811` 在 `camera_info` 解析失败时用它做默认值，使"帧名错了"这一事实在离线回放里静默消失 |

**补证据的方式**：给 `require_frame()` 增加第二个断言——帧名必须以 `_link`/`_frame`（体坐标系）或 `_optical_frame`（光学系）结尾，
并让"光学系帧名"出现在任何"目标是 `base_link`"的 TF 查询的 **source** 位时产生**显式 warning**。
现有单测 `test_camera_frame.cpp`（10 例）只覆盖 `camera_frame.hpp` 的纯函数，**没有**覆盖"驱动帧名 vs 语义"这一层。

### 2.2 ② 相机-车体外参：标定值还是硬编码？标定文件在哪？

#### 结论：**全部是硬编码/占位，没有任何实测产物。状态 `NOT_VERIFIED`。**

| 位置 | 内容 | 性质 | 证据 |
| --- | --- | --- | --- |
| `vision.yaml:23-30` `extrinsics.head_camera_to_base` | `translation: [0.22, 0.00, 1.28]`，`rpy: [-1.5707963, 0.0, -1.5707963]` | **硬编码**；注释自认"必须用标定脚本实测替换；此处是 D435i 光学系 X右/Y下/Z前 的典型装法" | `vision.yaml:24-30`（`rpy` 里两个 ±π/2 正是把光轴系转成车体系的标称旋转） |
| `vision.yaml:36` `extrinsics.wrist_camera_to_ee` | `translation: [0,0,0.08]`，`rpy: [-1.5707963,0,-1.5707963]` | **硬编码**；注释自认"必须实测替换" | `vision.yaml:32-36` |
| `vision.yaml:52,61` 内参 | `fx=447, fy=447, cx=424, cy=240, 848×480` | **硬编码**，且是**旧分辨率**（与实测 1280×720 内参 `fx≈606.35` 不符） | 对比 `reports/field_B/camera_info.json`：`fx=606.349, fy=606.379, cx=644.35, cy=361.71, 1280×720` |
| `servo.yaml:180-193` `camera_mount` | `declared: false`；`x/y/z/roll/pitch/yaw` 全 `0.0`；`origin: ""` | **双重不可用**：`declared:false` ⇒ `source=NONE`；即使改成 `true`，`origin` 为空也 ⇒ 不可用（`camera_frame.hpp:111-113`） | `servo.yaml:180-193` |
| `start_vision.sh:337-340` 台架 TF | `static_transform_publisher ... --frame-id base_link --child-frame-id camera_base`（`--z 1.25 --pitch 0.3`） | **占位**，脚本自己在 `:332` 写"！！这里的数值是**占位**，不是标定值 ！！" | `start_vision.sh:330-340` |
| `node.cpp:806` / `:804-813` | `head_to_base_ = pipeline_->frames().lookup(base_frame_, head_frame_)` —— 从 yaml 读，读不到用 `identity()` | 静态兜底来源 = 上面那份硬编码 yaml | `node.cpp:804-813` |

#### 标定工具在，但**没有产出文件**

| 项 | 证据 |
| --- | --- |
| 工具清单与用途 | `nvwa_vision/docs/calibration.md:7-12`：`calib_intrinsics` / `calib_extrinsics`（→ 写回 `extrinsics.head_camera_to_base`）/ `calib_color` / `collect_dataset` |
| 工具实现 | `meic_vision_bringup/src/calib_extrinsics_main.cpp`、`include/meic_vision_bringup/calib_extrinsics.hpp`；纯算法在 `meic_vision_common/src/calibration.cpp` |
| **标定产物文件** | **找不到**。`find . -name "*extrinsic*"` 只命中上面两个工具文件；`grep -rl "head_camera_to_base\|base_from_camera\|extrinsics" reports/` **0 命中**；`reports/*/camera_info.json` 只有内参 |
| 唯一的"实测"记录 | `reports/field_B/camera_info.json` 等是**内参**快照，不含外参 |

#### 因此新工程必须：**外参 = NOT_VERIFIED，直到有一份带 `origin` 的实测文件落到仓库里。**
补证据方式：跑 `ros2 run meic_vision_bringup calib_extrinsics`，把输出**写入文件**（例如
`field/calibration/head_camera_to_base.yaml`，含 `measured_at` / `operator` / 棋盘参数 / 残差），
并在 `migration_manifest.yaml` 里把该项从 `NOT_VERIFIED` 升级为 `VERIFIED`。

### 2.3 附带核实：R7 有没有 TF 树？

**没有。** R7 全仓只有**一个** URDF/xacro，是驱动自带的：

```
$ find /data/workspace/nvwa_vision \( -name "*.urdf" -o -name "*.xacro" \) -not -path "*/build/*" -not -path "*/install/*"
./drivers/azure_kinect_ros_driver/urdf/azure_kinect.urdf.xacro
```

第三方审查同样记录为 `MISSING`：`docs/audit/review_round3.md:118`
「TF 树 `base_link → camera_head_link → camera_optical_frame` | `MISSING`：仓库无 URDF/xacro，
TF 路径在生产中必然 `TF_UNAVAILABLE`」。

驱动的 launch 确实会拉起 `robot_state_publisher`（`driver.launch.py:37-44`），但发的是 `azure_description`
（`:48` remap），**不是** `robot_description`，因此不会和真机 URDF 抢同一个参数名——但也因此**不构成 `base_link` 的父节点**。

### 2.4 附：`camera_base` 的轴向不是 REP-103（本轮计算，可复算）

驱动 `publishDepthToBaseTf()` 用 `ros_camera_rotation * depth_rotation` 作为 `camera_base → depth_camera_link` 的旋转
（`k4a_calibration_transform_data.cpp:246-257`）。注意 `tf2::Quaternion::setEuler` 的参数顺序是 **(yaw, pitch, roll)**
（`/opt/ros/humble/include/tf2/tf2/LinearMath/Quaternion.hpp:67`），所以：

- `ros_camera_rotation.setEuler(-π/2, π, π/2)` ⇒ yaw=-90°, pitch=180°, roll=+90°
- `depth_rotation.setEuler(0, -6°, 0)` ⇒ 仅 pitch=-6°

按 `p_parent = R · p_child`（`TransformBroadcaster` 语义）算得：

| 子帧（`depth_camera_link`，光学系） | 在 `camera_base` 下的方向 |
| --- | --- |
| `+z`（光轴向前） | `(-0.995, -0.105, 0)` —— 即 `camera_base` 的 **−x** |
| `+x`（图像右） | `(-0.105, +0.995, 0)` —— 即 `camera_base` 的 **+y** |
| `+y`（图像下） | `(0, 0, -1)` —— 即 `camera_base` 的 **−z** |

即 `camera_base` 的 `+x` 指向"相机后方"、`+y` 指向"相机右侧"，**不是** x前/y左/z上。
这解释了为什么 `vision.yaml:30` 的 `rpy` 必须带两个 ±π/2：**否则任何"pitch=0 的直视安装"假设都是错的**。

---

## 3. 新工程的 frame 命名规范与三条禁令

### 3.1 命名规范（唯一来源，其它地方只能引用）

| 名字 | 语义 | 轴向约定 | 谁发布 | 变化性 |
| --- | --- | --- | --- | --- |
| `base_link` | 车体 | REP-103：x前 / y左 / z上 | **URDF/`robot_state_publisher`（URDF 或 `static_transform_publisher`）+ 定位栈给 `map→base_link`** | 帧本身固定，其位姿随车动 |
| `<cam>_optical_frame` | 相机光学系 | REP-103 光学系：x右 / y下 / z前（`solvePnP` 原生输出） | 静态 TF，父 = `base_link`（头部）或 `ee_link`（腕部） | 头部固定、腕部随臂动 |
| `<cam>_link` | **禁用** | —— | —— | 本工程不引入 `*_link` 形式的相机帧，避免"像体坐标系其实是光学系" |
| `map` | 全局地图 / 定位输出系 | REP-103 | 定位栈（`map→odom`） | 固定 |
| `odom` | 连续里程计系 | REP-103 | 里程计（`odom→base_link`） | 不移位、可漂 |
| `tower_site_NN` | **固定**塔位（赛场给定的应放位置） | REP-103，原点在场地基准 | 静态 TF 或 `map` 下的配置常量 | **永不变化**（不随观测） |
| `tower_NN_reference` | 已完成塔的**参考快照** | REP-103 | `tower_change_detector` 在"确认完成"时写一次 | 正常情况下**不变** |
| `tower_NN_observed` | **当前观测**位姿 | REP-103 | 感知（每次观测覆盖） | **每次都变** |

`NN` 为两位十进制序号（`00`–`99`），不得省略前导零——R8 的类名体系已经用两位（`RR_TOP_MIXED_RED_POS_X`）与
两位序号并存，新工程沿用两位序号以免字符串比较歧义。

### 3.2 三条禁令

**禁令 1（冒充）：禁止把 `<cam>_optical_frame` 的数值配 `base_link` 的名字发布，反之亦然。**
任何 `header.frame_id` 必须与数值的实际计算系一致；无法转换时**保留光学系标签**并给出 `reason`。
落地检查：每个发布点必须有 `EXPECT_EQ(pose_frame_id(extrinsic), message.header.frame_id)` 形式的单测
（R7 已有此范式：`test_camera_frame.cpp:166,182,194`、`test_relative_pose_message.cpp:181`）。

**禁令 2（缺失即拒绝）：禁止在没有 TF 的情况下用配置值"补"出车体系坐标。**
- `map → base_link` 不可用 ⇒ `SLOT`/`HOLE`/`BALL` 类事实一律 `UNKNOWN` + `detail=TF_MAP_UNAVAILABLE`，**禁止**用 `odom` 顶替。
- 腕部/动态链不可用 ⇒ **禁止任何回退**（R7 已经是这样：`node.cpp:3375-3379` 明确腕部不兜底）。
- 头部静态外参允许"一次性告警后回退"，但**必须**同时把该帧的 `source_level` 降到 `L3_PRIOR`（AGENTS.md §3.4 只允许 `L0_ROI_3D` 用于精放）。

**禁令 3（三种塔身份不混用）：`tower_site_NN` / `tower_NN_reference` / `tower_NN_observed` 必须是三个不同的 TF 名字。**
任何"塔动了"的结论必须由 `tower_change_detector` 在**结构 / 位置 / 塔顶朝向**三项上分别给出 `TruthValue`，
三项都 `TRUE` 才能输出 `MOVED`；任一项 `UNKNOWN` ⇒ 整体 `UNKNOWN`（AGENTS.md §5）。
禁止把 `tower_NN_observed` 直接当成 `tower_NN_reference` 的更新值（那会让"漂移"永久不可检测）。

### 3.3 TF 树应该长什么样

```
map                                  ← 定位输出系（SLAM/重定位给 map→odom）
 └── odom                            ← 里程计（不给 map→base_link，避免双源）
      └── base_link                  ← 车体，所有任务位姿的基准（URDF/静态TF 提供）
           ├── head_camera_optical_frame      ← 静态（标定产物，带 origin 可追溯）
           │     （x右 / y下 / z前）
           ├── lidar_link                     ← 静态
           └── arm_base                       ← URDF
                └── ee_link
                     └── wrist_camera_optical_frame   ← 随臂动，必须查最新 TF
                                                       （但位姿转换必须用采集时刻 stamp）

塔身份（与上面这条主干**并列**，都在 map 下，互不覆盖）：
map ─┬── tower_site_01        ← 静态：赛场给的应放位置（不随观测变）
     ├── tower_01_reference   ← 半静态：已完成时的参考快照（确认完成后写一次）
     └── tower_01_observed    ← 动态：当前观测位姿（每帧覆盖）
```

三条画图规则：
1. **主干只有一个根**：`map` 之上不得再挂父帧。
2. `base_link` 的父**只能是** `odom`（禁止同时挂 `map`，否则 `map→odom→base_link` 与 `map→base_link` 成环）。
3. 塔的三个帧**都在 `map` 下、都是叶子**，不得成为任何相机帧的父。

---

## 4. 新工程必须先验证的 TF 断言（每条给判定阈值）

> 「现状证据」列说明 R7/R8 里是否已有实测；`未实测` 的一律 `NOT_VERIFIED`。

| # | 断言 | 判定阈值 | 检查方式（命令级） | 现状证据 |
| --- | --- | --- | --- | --- |
| T1 | `base_link → head_camera_optical_frame` **存在** | `tf2_echo` 在 **2 s** 内返回，且**不是** `ExtrapolationException` | `ros2 run tf2_ros tf2_echo base_link <cam>_optical_frame` | **未实测**（R7 无 URDF、无静态 TF，靠台架占位）⇒ `NOT_VERIFIED` |
| T2 | 该变换的**平移模长**落在物理区间内 | `0.05 m < ‖t‖ < 1.5 m`（头部相机装高 1.2–1.3 m 的实测域，见 `vision.yaml:24`；下界 0.05 m 排除"忘了填翻译"的 0 值） | 读 `tf2_echo` 输出的 `Translation` 三个分量求模 | **未实测**。R7 台架值 `(0,0,1.25)` 模长 1.25（在区间内但是**占位**）；yaml 值 `(0.22,0,1.28)` 模长 1.299（在区间内但**未标定**） |
| T3 | 该变换的**旋转**与"镜头朝前下俯"一致 | pitch ∈ `[-35°, -5°]`（`vision.yaml:24` 声明俯角 15–20°，留 ±15° 余量）；且 `|roll| < 5°` | 从 `tf2_echo` 的四元数解 rpy | **未实测** |
| T4 | 同一变换**两次查询结果一致**（静态性） | 相隔 10 s 两次查询，平移差 `< 1 mm`、旋转差 `< 0.1°` | 两次 `tf2_echo` 相减 | **未实测** |
| T5 | `map → base_link` **存在且更新率达标** | 连续 30 s 统计：**平均更新率 ≥ 10 Hz**，且**最大间隔 < 300 ms** | `ros2 topic hz /tf` 不够（混了所有帧）；需订阅 `/tf` 过滤 `child_frame_id == "base_link"` 统计 | **未实测**（R7 无定位栈）⇒ `NOT_VERIFIED` |
| T6 | `map → base_link` **不跳变** | 相邻两帧平移增量 `≤ 0.5 m`、航向增量 `≤ 30°`；超限计一次 `TF_JUMP`，30 s 内 `> 2` 次判失败 | 同上订阅 | **未实测** |
| T7 | `odom → base_link` 与 `map → base_link` **不同源**（无环） | `ros2 run tf2_tools view_frames` 输出的树里，`base_link` 的**父节点数 == 1** | `ros2 run tf2_tools view_frames`（产出 `frames.gv`/`frames.pdf`）后解析 | **未实测** |
| T8 | 每帧传感器数据的 `header.frame_id` **在 TF 树中存在** | 启动后 30 s 内，`/rgb`、`/depth`、`/points`、`/odom` 四类消息的 `frame_id` 各自 **100%** 可在 TF 树中查到；出现 1 次即 `FAIL` | 订阅后 `tf_buffer.can_transform(base_link, msg.header.frame_id, msg.header.stamp)` | **R7 已知会 FAIL**：驱动发 `rgb_camera_link`，`vision.yaml:19` 期望 `head_camera_link`（`start_vision.sh:53-56` 已用 `--head-frame` 绕过）⇒ 配置级 `NOT_VERIFIED` |
| T9 | 腕部链 `base_link → wrist_camera_optical_frame` **随臂变化** | 手动动臂：`‖Δt‖` 变化 **> 5 mm** 或旋转变化 **> 1°**；若不变 ⇒ 说明是写死的静态 TF（错） | 臂静止 vs 动臂各查一次 | **未实测**（R7 无该链提供者）⇒ `NOT_VERIFIED` |
| T10 | 位姿转换用的是**采集时刻** TF，不是最新 TF | 构造：在 `stamp` 处与"最新"处的 TF 相差 > 10 mm 时，输出位姿应与 `stamp` 处一致（差 `< 0.1 mm`） | 单测（离线 `FrameGraph`，不需要 ROS） | **R7 有代码+单测**（`node.cpp:3339-3344`、`node.cpp:3354-3361`；`meic_vision_common` 的单测在无 ROS 环境跑），但**无实车证据** |
| T11 | `tower_site_NN` / `tower_NN_reference` / `tower_NN_observed` **三个名字互不相同** | 对每个 `NN`，三者字符串**两两不等**；且 `tower_NN_reference` 的 TF 在两个观测周期之间**平移变化 < 1 mm** | 单测 + 运行 60 s 采两周期 | **R7/R8 均无此三帧** ⇒ `NOT_IMPLEMENTED` |
| T12 | `tower_NN_observed` 的**更新率**与观测率一致 | 观测周期内（R7 空闲 5 Hz / 请求 20 Hz，见 `detector_params.yaml:40`）`observed` 帧更新率 **≥ 1 Hz** | 订阅 `/tf` 过滤过滤 `tower_*_observed` | **未实测** |

**其中 T1/T2/T3/T4 是"必须最先通过"的四条**——它们同时是 §2.2 那份缺失的外参的证据形态：
外参一旦标定出来，T1–T4 就应当**自动**通过。若 T1 通过而 T2/T3 超出区间，说明标定文件写错或装反了。

---

## 5. 结论

1. **frame 名清单共 17 个（R7）+ 2 个（R8）**，核心缺陷是 **`rgb_camera_link` / `depth_camera_link` 是光学系却带体坐标系后缀**，
   驱动代码内 `grep -i optical` 零命中、没有任何提示。这是「相机帧冒充车体帧」能反复出现的**结构性原因**，
   比单个 bug 更难修，必须靠新工程的命名规范（§3.1 明确禁用 `*_link` 形式的相机帧）+ 断言（T8）双管。
2. **「用相机帧冒充车体帧」在 R7 确曾发生**（`RelativeTargetPose`/`LogoPoseStatus`/`LogoOffset` 三处，
   数值光学系 + 标签 `camera_head_link`），已由 `camera_frame.hpp` + `pose_frame_id()` 修复并带 10 例单测；
   但 `require_frame()` 仍是纯字符串比较（`tf.cpp:241`），**只防接错相机、不防用错系**。
3. **相机-车体外参全部是硬编码/占位，无任何实测产物** ⇒ `NOT_VERIFIED`。
   `vision.yaml:30` 是"典型装法"、`servo.yaml:180-193` 是 `declared:false` + `origin:""`、`start_vision.sh:337` 是自带"占位"警告。
   标定工具存在但从未落盘。这是新工程**第 1 优先**要补的证据。
