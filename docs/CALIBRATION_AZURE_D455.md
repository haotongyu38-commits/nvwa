# BR 两台 RGB-D 相机标定与验证（Azure Kinect + RealSense D455）

本文针对 BR 小电脑（Ubuntu 22.04、ROS 2 Humble），不包括你已掌握的 USB 单目相机标定。**请先确认相机到底固定在车体还是安装在运动的手腕上，再选择外参流程。** 所有测量用米、角度用弧度；所有内参/外参记录设备序列号、分辨率和驱动版本。禁止填“猜的”标定值。

## 先区分三个完全不同的概念

1. **各相机内部标定 / 出厂标定**：RGB 的 fx,fy,cx,cy、畸变；Depth 的内参；设备内 RGB↔Depth 外参。通常 Azure SDK / librealsense 已给出，第一次不要盲目覆盖。
2. **深度对齐**：把 **同一台** RGB-D 的 depth 变换到该台彩色相机视角，使深度像素 (u,v) 与 RGB 像素对应。对齐后的 CameraInfo 应属于彩色相机且宽高匹配；未对齐深度不可以直接用 RGB 像素索引。
3. **安装外参（必须自己标定）**：Azure 彩色相机光学坐标系 ↔ BR base_link，以及 D455 彩色光学坐标系 ↔ base_link（固定时）或 wrist_link（腕部运动时）。Azure 与 D455 同时标定不会自动得到机器人外参。

## A. Azure Kinect：先确认出厂内参并对齐深度

1. 为相机稳定供电、使用可靠 USB3 端口；先只开 Azure，固定 color_resolution、depth_mode、fps 并记录序列号。Azure SDK 的标定与 color_resolution/depth_mode 配置相关，切换模式后必须复核。
2. 启动**你实际安装的 Azure ROS 2 驱动**（驱动包名可能不同，不写死）。用 `ros2 topic list | grep -E 'rgb|color|depth|camera_info'` 找准确话题；`ros2 topic echo --once <camera_info_topic>` 检查 width/height/K/D/frame_id。
3. 让驱动或 Azure SDK 使用设备 RGB↔Depth 标定完成 **depth_to_color**（API 类似 k4a_transformation_depth_image_to_color_camera）。验证对齐输出时间戳、单位和 frame_id；不要假设所有驱动都提供相同话题名。
4. 对着边缘清楚的板子、箱体和不同距离的平面查看 RGB 上的边界是否与深度跳变贴合；校验前/后/左/右与中心及图像四角。若有大偏差，检查 SDK 流模式、对齐方向、设备时间戳，而不是调整 PnP 系数“掩盖”错位。
5. 只在校验板重投影/距离误差异常、相机遭撞击或工况严重变化时才考虑重新做 RGB 内参标定；重标定后需把 CameraInfo 与驱动内的深度配准参数保持一致。
6. 建议保存数据： `calibration/azure/<serial>_color_<resolution>.yaml`（可见光内参）、`calibration/azure/<serial>_rig_extrinsic.yaml`（安装外参）、depth 单位与有效深度区间的记录。该文件名是工程建议，不是驱动强制约定。

**官方参考**：Azure Kinect Sensor SDK 的 `k4a_device_get_calibration()`、`k4a_transformation_depth_image_to_color_camera()`；厂商原始内参不应被随意手填。

## B. D455：确认内参、Depth→Color、深度尺度

1. 在 Intel 小工具 / ROS RealSense 驱动上查看设备序列号，选择固定的 color/depth 分辨率和帧率。通过 RGB/depth `CameraInfo` 检查两个独立内参；不能拿 Azure 的内参替代 D455 的。
2. 使用 librealsense `rs2::align(RS2_STREAM_COLOR)`，或 ROS RealSense 驱动的对应 align_depth 配置，输出 **depth aligned to color**。在 ROS 2 中同时检查 `color/image_raw`、`color/camera_info`、`aligned_depth_to_color/image_raw` 的实际话题。不同驱动版本命名不同。
3. D455 原始深度 Z16 的单位由 depth_scale 决定；使用对应驱动输出单位，不能一概假设浮点米或固定 0.001。对齐深度的单位以实际消息编码 `16UC1` / `32FC1` 和驱动文档为准。
4. 以已知距离校验深度：不同距离选中心和四角，记录深度中值 / 空洞比例 / 抖动；检查近距离反射物与遮挡边缘，标记不可测区域。
5. 工厂标定正常时，优先沿用设备内参/外参。若撞击、温漂等造成持续误差，再按照官方 D400 Calibration Tools 检查并校正；不将当前工厂值直接改成“看起来更准”的数字。

**官方参考**：Intel RealSense librealsense `rs2::align`、D400 Calibration Tools 和 SDK `get_intrinsics()/get_extrinsics_to()`。

## C. 把相机标定到 BR 本体（你必须做的几何步骤）

### C1. Azure 固定在车头时：标定 base_link → azure_color_optical_frame

先建立 TF 关系 `base_link → azure_link → azure_color_optical_frame`，link 与 optical frame 的轴向变换必须遵循 ROS optical 约定：
- base_link: +X 前、+Y 左、+Z 上。
- camera optical: +Z 前、+X 右、+Y 下。

建议流程：
1. 明确 BR 的 `base_link` 原点（底盘几何/运动学参考点）和相机实际安装位置；用卡尺/尺子测初始 xyz，测相机机械安装姿态作为初值。
2. 固定一块已知尺寸的棋盘/AprilTag 标定板在**可测的场地参考点**上。实际板边长、AprilTag 实际尺寸必须物理测量，不以打印文件中的“设计尺寸”为真。
3. 固定 BR 不动，从多角度/距离观察标定板，OpenCV 检测标定点、通过 solvePnP 估计 `T_camera<-board`。
4. 同时获取标定板在 base_link 中的真实位姿 `T_base<-board`（通过机械量具、总装 CAD + 实测、全站仪或其它可靠手段）；计算 `T_base<-camera = T_base<-board * inverse(T_camera<-board)`。采集多个姿态、独立优化，并剔除离群。
5. 如果没有标定板在 base_link 的可靠位置，**只看图像无法求出相机相对底盘的绝对外参**；需要已知机器人运动/外部测量、专门的手眼算法或测量仪器。
6. 使用 tf2 静态 TF 发布安装外参（但不要与 robot_state_publisher 同时重复发布同一 TF）。再在 RViz 将已知标定板角点从 optical 变换至 base_link，检查 xyz 和法向、左右方向都正确。

### C2. D455 固定在 BR 车身时

和 Azure 的 C1 完全同法，只是目标父框架为 `base_link`、子框架为 `d455_color_optical_frame`。两相机在同一组共享已知标定板上观测，可间接校验 `T_azure<-d455` 是否与机械安装一致。**两个独立标定的结果要形成闭合检验**。

### C3. D455 装在运动的腕部时（非常重要）

不能发布固定的 `base_link → d455`！必须有：
`base_link → arm_base → joint frames → wrist_link → d455_link → d455_color_optical_frame`。
由 robot_state_publisher 与**真实编码器关节角**动态计算 `base_link → wrist_link`；相机与末端固定支架之间的安装外参 `T_wrist<-camera` 才是静态。

推荐眼在手上的手眼标定：
1. 标定板 **固定在机器人外部**，机器人腕部相机从 15～25 个不同的姿态观察它；姿态需要充分改变旋转轴方向，避免仅做纯平移或围绕单一轴转动。
2. 每次同时保存机械臂真实关节角 / 正运动学 `T_base<-wrist` 和标定板 PnP `T_camera<-board`，且时间同步。
3. 使用 OpenCV `calibrateHandEye` 或等价 AX=XB 方法求 `T_wrist<-camera`，并在独立姿态下复测。注意 OpenCV 接口的 gripper2base 和 target2cam 方向，输入前逐个写清楚变换方向，不能凭函数名猜。
4. 如果没有可靠关节编码器或末端正运动学，这一步不能完成可靠手眼标定；此时禁止用 D455 为高精度操作提供“已验证”的底盘坐标位姿。
5. 将腕部动态 TF 的时间戳与图像同步。机器人运动期间，绝对不能用采图时刻之外的腕部外参。

## D. 时间同步、内参/外参与 ROS2 检查

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep -E 'camera_info|color|depth|joint_states|tf'
ros2 topic hz /br/head/color/image_raw
ros2 topic hz /br/head/aligned_depth
ros2 topic echo --once /br/head/color/camera_info
ros2 run tf2_ros tf2_echo base_link azure_color_optical_frame
ros2 run tf2_ros tf2_echo base_link d455_color_optical_frame
```

上面是 `configs/cameras/` **建议的映射话题**，你实际的 SDK 驱动应 remap/配置后使用；不存在时先查看 `ros2 topic list`。注意只有单一有效 TF 发布者；静态相机外参保存到 robot_description/标定配置，不应让多个节点抢着发布。

调试时必须记录每台相机：
- serial、型号、RGB/Depth 模式、分辨率、设备固件、ROS 驱动版本。
- 真实 `CameraInfo` 的 K、D、R、P 与光学 frame_id。
- 深度 encoding、尺度、彩深时间差的分布（不要只看平均值）。
- 安装外参旋转、平移以及参考点和标定板的真实尺寸。
- 用真实坐标系验证独立标定板的 6DoF 位姿误差；**不要只看软件重投影误差**。

建议初始筛选门槛（必须由实测调参，不是官方标准）：彩深时间差小于 30ms、保守重投影 RMSE 小于 2–3 像素、在预期操作距离独立实测平移和 yaw 误差。若指标未达标则输出 UNKNOWN/DEGRADED，禁止把深度转化为“可信完成放置”。

## E. 本仓库的接线方式

- 双 RGB-D：`configs/cameras/br_dual_rgbd.yaml`。
- 单 RGB-D+N USB：`configs/cameras/br_rgbd_multi_usb.yaml`。
- `nvwa_br_camera_flex` 将**同一相机**的图像、该相机 CameraInfo 和时戳/光学 frame 一致的对齐深度发布至 `/br/camera/...`。RGBD 不可用时仅发布 RGB + CameraInfo、由后级 PnP 降级；绝不借别人的深度。
- 腕部 D455 若移动，所有 `map<-camera_optical_frame` TF 查询都必须用观测时刻，不能用最新时刻。
- USB 只会标定内参并不意味着它在 `map` 中有正确安装外参。要融合 BR 任何相机的目标，需要两者都成立。

## F. 现场判定“已标定完成”的检验

1. 静态标定板在 RGB 与 aligned-depth 边缘叠合；
2. 相机内参/深度尺度/帧名在驱动重启后不变且与当前分辨率一致；
3. 标定板位置从两台相机转换到 base_link 后互相一致（误差用实测给出）；
4. 腕部移动时位置变换连续且无明显滞后；
5. rosbag 重新回放的估计结果与实时同源，无遮挡视角变化时不会发生 90/180° 假翻转；
6. TF、深度或标定失效时系统明确降级且不执行精对齐。

## G. 离线安装外参求解器（B05）

新增 `scripts/calibrate_camera_mounts.py`。输入 JSON 模板：`configs/cameras/mount_calibration.template.json`。使用实际测量的 T_base_board、PnP T_camera_board 和（运动腕部）同一时刻的 T_base_parent，求解 T_parent_camera = inverse(T_base_parent) * T_base_board * inverse(T_camera_board)。固定安装的 parent 为 base_link，运动腕部的 parent 必须是实际腕部 TF。矩阵为齐次 4x4，米，列向量约定。

每台相机至少 6 个拟合样本和 3 个独立验证样本，采集时间不能重复。拟合使用一致性 medoid 与 SO(3) SVD 平均，验证不剔除失败样本。阈值由实测要求填写，不以合成数据替代。数据必须来自有可靠坐标基准的标定板；本工具不能凭图像单独推断机器人安装外参，也不能替代无已知板位姿时的手眼标定。

```bash
python3 scripts/calibrate_camera_mounts.py measured.json calibration_report.json
python3 scripts/test_camera_mounts.py
```

输出仅为候选外参和独立验证误差，拒绝覆盖已有文件，永远不自动授权 TF 发布。实际录制、物理验证及部署仍需完成。
