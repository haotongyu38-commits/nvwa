# NVWA Robotics — ROBOCON「女娲补天」双机器人 C++17 上位机

统一代码仓库，**两台机器人、两台独立小电脑**。BR 使用 NVIDIA GPU / TensorRT FP16，TR 使用 Intel CPU / OpenVINO。Ubuntu 22.04 + ROS 2 Humble + C++17。**比赛期间 TR 与 BR 不互通数据；TR 始终遥控器优先。**

> 当前仓库包含大量可用的 C++ 核心、ROS 消息和节点，但尚未达到整场比赛自动运行验收标准。一个节点能够编译、模型检测达到高 mAP，都不等于机械操作完成。导航、定位、串口停止、视觉确认必须分别验收。

## 0. 哪台机器人用哪个模型？

| | BR 建筑机器人 | TR 手动运输机器人 |
|--|--|--|
| 计算机 | NVIDIA 显卡 | Intel CPU / 核显，**无 NVIDIA 显卡** |
| 相机 | Azure Kinect + D455，或 1 台 RGB-D + N 台 USB | 自己的单目 USB/工业相机 |
| 推理 | TensorRT 10 FP16、YOLO11-Pose、3 类 8 关键点 | OpenVINO CPU、单独的 YOLO11 Detect 模型 |
| MEIC LOGO PnP | **BR 独占** | 不部署此功能 |
| 控制 | 目标感知/导航/建塔/修塔/五色石 | 手动控制优先，视觉仅辅助 |
| 串口 | 5ms / 200Hz，四个字节 'M' 'E' 'I' 'C'，无 CRC | 独立电控，由 TR 自己决定 |

两机代码可以共同存放在 GitHub，但**任何上场期间的互联都不得作为功能依赖**。

## 1. 项目布局（从 GitHub main 直接对应）

~~~text
nvwa/
├── nvwa_common/                   纯 C++17 算法、几何、规则、串口序列化
├── nvwa_interfaces/               .msg/.action
├── nvwa_usb_camera/               通用 C++17 V4L2 USB 相机
├── nvwa_br/
│   ├── nvwa_br_camera_flex/       2×RGB-D 或 1×RGB-D+N×USB 相机入口
│   ├── nvwa_br_tensorrt/          NVIDIA YOLO11-Pose TensorRT 10
│   ├── nvwa_br_pose_fusion/       RGB-D/单目 PnP 位姿
│   ├── nvwa_br_top_face/          顶面颜色/方向原始证据
│   ├── nvwa_br_world/             8 个固定塔位与塔层候选
│   ├── nvwa_br_evidence/          完整三维塔结构几何门槛
│   ├── nvwa_br_verifier/          V3 结构规则、多帧核对
│   ├── nvwa_br_monitor/           长期塔 ID、事件
│   ├── nvwa_br_mission/           Nav2 取消/驻停/任务抢占
│   ├── nvwa_br_meic_logo/         BR 侧 MEIC LOGO 四角点 PnP
│   ├── nvwa_br_usart/             BR 唯一正式 USART 出口
│   ├── nvwa_br_serial/            旧参考串口；不能同时占用同一设备
│   └── nvwa_field_tools/          官方场地先验地图生成
├── nvwa_tr/nvwa_tr_openvino/       Intel OpenVINO C++17 Detect
├── configs/cameras/               双 RGB-D / RGB-D+USB 配置模板
├── configs/deployment/            br.env、tr.env 的 .example
├── models/br/tower_pose/          BR best.engine
├── models/tr/vision/              TR model.xml、model.bin
├── deployment/systemd/            可选的开机用户服务
├── scripts/                       导出、构建、启动、设备检查、自启
├── field/                         V3 规则、八塔位置配置（缺少真实数据时拒绝启动）
├── docs/                          接口、标定、安全、V5 对照
└── research/                      历史 R7/R8 参考，不作为主运行包
~~~

ROS 包分布在根目录及 nvwa_br、nvwa_tr 下；使用 colcon 自动发现。

## 2. 安装前准备

BR 和 TR **分别执行**：

~~~bash
cd /data/workspace/nvwa
source /opt/ros/humble/setup.bash
./scripts/check_hardware.sh br      # BR 执行
./scripts/check_hardware.sh tr      # TR 执行
~~~

检查 Ubuntu 22.04、ROS 2 Humble、C++17、OpenCV、Eigen、yaml-cpp。BR 专门检查 NVIDIA 驱动、CUDA、TensorRT 10；TR 专门检查 OpenVINO C++ Runtime 和 USB 相机。不要在 Intel TR 上安装 TensorRT，不要在已配置好的 Ubuntu 上随意升级 CUDA，不要执行 sudo apt autoremove。

**相机标定必读**：[Azure Kinect + D455 详细标定手册](docs/CALIBRATION_AZURE_D455.md)。USB 内参标定已由用户负责；RGB-D 仍需做出厂内参与深度对齐核验、到 BR 机体的安装外参。如果 D455 随手腕运动，必须用动态 TF 和 hand-eye 标定，不能用固定 base_link 到 D455。

## 3. BR：先把自己的 YOLO11-Pose best.pt 转成 FP16 Engine

~~~bash
# 必须在 NVIDIA BR 小电脑上导出或在硬件/软件完全兼容的 NVIDIA 环境
./scripts/export_br_fp16.sh /absolute/path/to/best.pt
./scripts/build.sh br
cp configs/deployment/br.env.example configs/deployment/br.env
# 编辑 br.env：摄像头配置为 dual_rgbd 或 rgbd_multi_usb
./scripts/run_br.sh vision
~~~

模型放在 models/br/tower_pose/best.engine。导出脚本调用官方 Ultralytics CLI，指定 half=True、batch=1、nms=False、静态图像尺寸；正式推理节点仍是 C++17。必须检查实际 Engine 的输入输出 dtype：当前 C++ 解码器要求 float32 I/O 和原始 31 通道 YOLO Pose 输出，**不兼容时应拒绝启动而不是强行解释**。训练模型的检测 mAP 和 pose mAP 不能替代 6DoF 毫米误差验证。

BR 两种相机配置：

- configs/cameras/br_dual_rgbd.yaml：Azure Kinect + RealSense D455。
- configs/cameras/br_rgbd_multi_usb.yaml：Azure + USB 前/侧；可以新增任何合理数量独立相机及驱动配置。

CameraFlex 不提供 Azure / librealsense SDK 驱动；需先启动设备驱动并映射实际话题。camera_info、aligned_depth、frame_id、timestamp 和静态/动态 TF 必须同属该相机；无 Depth 时退化为 PnP。

## 4. TR：Intel 专用 OpenVINO，绝不运行 BR TensorRT

~~~bash
# 在训练/导出环境执行；正式运行 TR 依旧 C++17
./scripts/export_tr_openvino.sh /absolute/path/to/tr_detector.pt
# 把 .xml + .bin 拷贝到 TR: models/tr/vision/
./scripts/build.sh tr
cp configs/deployment/tr.env.example configs/deployment/tr.env
# 修改 NVWA_TR_CLASSES、NVWA_TR_USB_DEVICE / topic
./scripts/run_tr.sh
~~~

TR 使用 **自己训练的 Detect 模型**，默认 OpenVINO CPU，输出 /tr/vision/detections。不要将 BR 的 8 关键点 Pose Engine 当成 TR 单目检测模型。单个 USB 相机可在 tr.env 中指定 /dev/v4l/by-id/ 设备，由 C++ V4L2 节点自动启动；也可用其它厂商驱动先发布 /tr/camera/image_raw。

## 5. 一键启动、日志、开机服务

~~~bash
./scripts/run_br.sh vision             # BR 视觉（不启动运动）
./scripts/run_br.sh mission            # BR 默认禁止实际 Nav2 运动的任务调度
./scripts/run_tr.sh                    # TR 视觉（不发控制指令）
./scripts/install_autostart.sh br install  # BR 执行
./scripts/install_autostart.sh tr install  # TR 执行
./scripts/install_autostart.sh br enable   # 在 BR 手动确认后打开用户自启
./scripts/install_autostart.sh tr enable   # 在 TR 手动确认后打开用户自启
systemctl --user status nvwa-br.service
journalctl --user -u nvwa-br.service -f
./scripts/stop_all.sh br
~~~

上述 enable 不会立即启动服务。无人登录自动开机还要按管理员策略配置用户 lingering。systemd 默认 perception only，真实底盘和机械臂动作仍关闭。旧 nvwa_br_serial 与 nvwa_br_usart **不能同时连接同一个 USB 串口设备**。

## 6. 八塔数据链：候选≠事实≠成功放置

~~~text
Azure / D455 / USB
    → YOLO11-Pose 8 个关键点
    → PnP + 对齐深度 / 几何融合
    → map 下的逐块位置
    → 八塔站点归属、结构候选 /br/world/tower_candidates
    → 完整三维证据 /br/vision/full_tower_layers
    → nvwa_br_evidence (350/200 尺寸、层高、支撑/遮挡门槛)
    → /br/world/tower_verification_evidence
    → nvwa_br_verifier (官方 V3 rulebook + 多帧确认)
    → /br/tower/observed (verified=true)
    → nvwa_br_monitor (永久塔 ID、基准、对手修改事件)
    → MissionDispatcher
    → Nav2 CANCEL 真实结果 → STM32 STOP_HOLD 真实结果
    → 修塔请求/电控 ReceiveData 完成反馈 → 视觉复查
    → 重新规划原任务
~~~

这里仍然缺 **从实际彩深点云生成全层证据的完整生产者**。不能把 YOLO 候选直接伪造成已验证塔；新证据门槛只是检查测量输入的几何与层序。尤其 RED_LEFT / RED_RIGHT 是图像局部颜色方位，不能等同 RED_UP / BLUE_UP 纯色面朝上，后者必须有直接观测的上表面和法向证据。

正式 V3 塔型配置 field/tower_rules.template.yaml 默认 approved:false；未核对任务书前拒绝作为可信规则。

## 7. 串口电控：5ms、ReceiveData、无 CRC

- 固定发送周期 **5ms / 200Hz**（常规 Linux wall timer，不是硬实时）。
- 四个独立的字节帧头：'M' 'E' 'I' 'C'，不是旧 0xA55A，**无 CRC**。
- 上位机聚合全量导航、视觉、八塔与任务数据并发送；默认不自动执行真实运动。
- STM32 回复在 ROS 中统一成 ControllerFeedback：sequence、operation、command_received、actuator_stopped、controller_healthy、operation_completed、physical_result_verified、fault。
- STOP_HOLD 不能只看命令发送成功；修塔也不能只看电控 operation_completed，必须在完成后再采集新的视觉证据。

**旧 ReceiveData 字段尚未得到精确结构体定义**：之前上传的 usart.zip 引用了缺失的 TRT/include/types.h。新串口帧和旧控制板不保证二进制兼容，须以你的最终 STM32 协议对齐，见 [映射说明](docs/CONTROLLER_RECEIVEDATA_MAPPING.md)。

## 8. 定位、TF、规则与安全

- 全局定位持有 map → odom；Point-LIO 适配持有 odom → base_link；TF 发布权唯一。
- 每次相机数据从拍摄时刻查询 camera optical → map，不用当前时刻的腕部姿态冒充历史。
- 固定场地塔位是静态 TF；实际塔观测是动态 TF；历史事实由世界模型存储。
- V3 规则以有来源的官方数据为准；没有实际场地图/八塔位置/结构表时不能让 Nav2 “猜着走”。
- TR 手动遥控优先，不运行 BR 任何节点和运行时跨车消息。
- 定位 LOST、深度失效、控制器不健康、操作超时必须 fail-closed，故障不能自动当 SUCCESS。

## 9. 编译测试与排障

~~~bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select nvwa_common
colcon test-result --verbose
ros2 topic list | grep -E '^/br/|^/tr/'
ros2 topic hz /br/vision/cuboid_keypoints
ros2 topic echo --once /br/tower/events
~~~

遇到失败：
- TensorRT：检查 Engine 所在 GPU 和 TRT 版本、I/O dtype 和形状；先读 docs/TENSORRT_RUNTIME.md。
- OpenVINO：检查 model.xml/bin、class_count、Detect 模型输出和 OpenVINO CPU Runtime。
- RGB 与深度不齐：检查源相机的 SDK 对齐、实际分辨率和拍摄时间戳。
- PnP 旋转跳 90/180°：检查 8 关键点和 CAD 顶点对应及几何对称性。
- 候选塔有、可信塔无：检查是否缺完整层观察/上表面纯色/规则，**禁止绕过**。
- 串口无响应：检查 /dev/serial/by-id/、实际波特率、配置和下位机 sequence。

## 10. 推荐阅读顺序

1. **[Azure Kinect 与 D455 标定流程](docs/CALIBRATION_AZURE_D455.md)**
2. [部署、模型、两机自启](docs/DEPLOY_BR_TR.md)
3. [八塔完整证据门槛](docs/TOWER_EVIDENCE_PIPELINE.md)
4. [修塔下位机 ReceiveData 接口](docs/CONTROLLER_RECEIVEDATA_MAPPING.md)
5. [V5.0 架构差距和剩余任务](docs/V5_GAP_AUDIT_20261124.md)
6. [BR 视觉完整运行手册](docs/BR_VISION_CHAIN_RUNBOOK.md)
7. [安全及任务事件握手](docs/BR_EVENT_HANDSHAKE.md)
8. [完整 ROS 消息定义](docs/BR_CHAIN_INTERFACES.md)

## 11. 代码质量约束

所有生产节点 C++17，所有测试用真实编译和测试记录；不伪造硬件测试成功。不删除历史可用代码、不重装 CUDA/TensorRT、不把数万张训练图和 rosbag 提交到 Git。先通过 CI，再进行硬件静态台架验收，再允许任何移动测试。
