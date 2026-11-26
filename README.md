# NVWA Robotics — ROBOCON「女娲补天」双机器人上位机

> **C++17 · ROS 2 Humble · BR NVIDIA TensorRT FP16 · TR Intel OpenVINO**

本仓库使用一套公共算法源码、两台独立机器人小电脑。**BR（建筑机器人）**是 NVIDIA GPU 机器，安装 MID360、RGB-D（可选择 Azure Kinect + D455 或单 RGB-D + 多 USB）并负责 MEIC LOGO PnP、八塔、导航和修复；**TR（运输机器人）**是 Intel 小电脑，使用 OpenVINO 做本地视觉辅助，遥控器始终优先。两车之间不建立无线/网络数据链路或 DDS bridge。2026-11-15 官方规则问答允许 BR 将 TR 的灯光变化及二维码作为可感知环境变化；本项目仅做被动光学状态观察，不传任务、目标塔、动作或优先级指令，BR 始终自主决策。见 docs/V6_VISUAL_COORDINATION_TASK.md。

## 1. 当前实现范围（务必先读）

| 组件 | 源码状态 | 不能误认为已验证的事情 |
| --- | --- | --- |
| BR YOLO11n-Pose → TensorRT | C++17 推理节点及 FP16 导出脚本已有 | 真机 GPU/Engine 实测、精度未验收 |
| BR RGB-D + USB | 两套 YAML、多相机选择器已有 | Azure、D455 SDK 驱动和相机外参需要实机配置 |
| RGB-D PnP 几何融合 | 初步 C++17 实现 | 八角点对称歧义/深度实测误差仍需测量 |
| V3 八塔 | 候选追踪、保守三维完整证据门槛、规则核验、变化事件已有 | **完整层测量生产者还需要实物数据；布尔证据绝不能伪造** |
| BR 修塔 | 电控序号反馈 + 修复后 3 帧视觉复核 + 超时拒绝已写 | 完整 BehaviorTree.CPP 调度和真实 STM32 协议还未实测 |
| BR 5ms USART | 帧头四字节 M E I C，无 CRC，200Hz 结构体发送及接收解析 | 你旧包缺失 TRT/include/types.h；实际 ReceiveData 字段待一致化 |
| TR Intel | C++17 OpenVINO Detect、V4L2 摄像头、模型导出已有 | 实际 Intel OpenVINO Runtime + TR 模型验证未完成 |
| 导航 | 部分 Point-LIO / 地图 / Nav2 适配 | 真实场地几何、坡道台阶、全局定位与唯一速度仲裁未完成 |

**代码存在、CI 通过、实机可用是三个不同的状态。** 未经真实相机、TF、运动控制和电控反馈验证，禁止开启自动物理操作。

## 2. 实际工程目录

```text
nvwa/
├── nvwa_interfaces/                  # ROS 2 自定义 msg/action
├── nvwa_common/                      # 可测试 C++17 几何/规则/跟踪/修塔校验
├── nvwa_usb_camera/                  # 通用 C++17 V4L2 相机
├── nvwa_br/
│   ├── nvwa_br_camera_flex/          # 双 RGB-D 或单 RGB-D + 多 USB
│   ├── nvwa_br_tensorrt/             # BR NVIDIA 推理
│   ├── nvwa_br_pose_fusion/          # 单目 PnP + RGB-D 位姿
│   ├── nvwa_br_top_face/             # 顶面视觉候选（注意不等于纯色向上）
│   ├── nvwa_br_world/                # 长期塔位、构件候选
│   ├── nvwa_br_evidence/             # 实测塔层与颜色完整证据筛选
│   ├── nvwa_br_verifier/             # 官方规则校验与多帧一致
│   ├── nvwa_br_monitor/              # 已建塔参考、变化事件
│   ├── nvwa_br_meic_logo/            # BR 观察 TR 上的 MEIC LOGO
│   ├── nvwa_br_tr_observer/          # BR 被动读取 TR 可见库存/灯态（不发指令）
│   ├── nvwa_br_mission/              # Nav2 所有权、驻停、修塔监督
│   ├── nvwa_br_usart/                # 唯一主串口，SendData/ReceiveData 映射
│   ├── nvwa_br_serial/               # 历史串口包，不得与 usart 同时占设备
│   └── nvwa_field_tools/             # 场地先验地图工具
├── nvwa_tr/nvwa_tr_openvino/         # TR Intel CPU 检测
├── configs/cameras/                 # 双 RGB-D / RGB-D+USB 两套配置
├── configs/deployment/              # br.env.example、tr.env.example
├── models/br/tower_pose/            # best.engine
├── models/tr/vision/                # model.xml + model.bin
├── field/                           # V3 场地、塔结构规则（未经核实禁止 approved）
├── deployment/systemd/              # 独立用户服务
├── scripts/                         # 构建、模型导出、启动、诊断、停止
├── docs/                            # 校准、架构、协议、故障与状态
└── research/                        # 仅供对照的 R7/R8 历史实现
```

## 3. 首次使用：先拉取，再构建

在 **BR 小电脑（NVIDIA）** 执行：

```bash
cd /data/workspace/nvwa
git pull --ff-only
source /opt/ros/humble/setup.bash
./scripts/check_hardware.sh br
./scripts/build.sh br
cp -n configs/deployment/br.env.example configs/deployment/br.env
```

BR 的模型权重在有 NVIDIA GPU 和 Ultralytics CLI 的导出环境转换，使用官方接口 FP16：

```bash
./scripts/export_br_fp16.sh /path/to/your/tower/best.pt
# 结果：models/br/tower_pose/best.engine
```

只有**真实**相机驱动已经发布配置文件声明的 RGB、CameraInfo 和 aligned-depth，并且完成 TF 后，再运行：

```bash
./scripts/run_br.sh vision
```

选择相机布局，在 `configs/deployment/br.env` 中设置 `NVWA_BR_CAMERA_PROFILE=dual_rgbd` 或 `rgbd_multi_usb`。第一套默认 Azure Kinect + D455，第二套可以添加多个 USB 相机；编辑对应 YAML 添加独立 ID、光学 frame、相机话题。**CameraFlex 是视觉输入切换器，不是 Azure/D455 厂商驱动。**

在 **TR Intel 小电脑** 执行：

```bash
cd /data/workspace/nvwa
git pull --ff-only
source /opt/ros/humble/setup.bash
./scripts/check_hardware.sh tr
./scripts/build.sh tr
cp -n configs/deployment/tr.env.example configs/deployment/tr.env
```

TR 使用单独训练的 YOLO11 Detect 模型，经官方导出后将 `model.xml`、`model.bin` 放到 `models/tr/vision/`。开发导出环境运行：

```bash
./scripts/export_tr_openvino.sh /path/to/TR/detector.pt
# 结果：models/tr/vision/model.xml + model.bin
./scripts/run_tr.sh
```

TR 独立发布 `/tr/vision/detections`，默认 OpenVINO `CPU`，不发布底盘控制指令。**不要给 Intel TR 安装 TensorRT，也不要把 BR 的八关键点 Pose 模型当成 TR Detect。**

## 4. 标定 Azure Kinect / D455（必须做）

你已经会 USB 相机内参标定。对两个 RGB-D 相机还需：①核对各自 SDK 的出厂 RGB/Depth 内参、深度尺度；②用设备内部标定实现 Depth→Color 对齐；③测量和优化到 BR `base_link` 的安装外参；④如果 D455 装在机械臂腕部，使用编码器 + 运动学 + 多姿态手眼标定得到 `wrist_link → d455` 固定外参，再用实时动态 TF 得到相机在底盘的位置；⑤标定后使用独立板子检验实测 6DoF 误差，不能只看重投影误差。

**完整逐步教程： [Azure Kinect 与 RealSense D455 标定](docs/CALIBRATION_AZURE_D455.md)**。请严格区分 RGB/Depth 对齐、单台相机内参和相机安装外参。若缺一项，RGB-D 精确位姿必须降级或拒绝。

## 5. BR 视觉、八塔和修塔流程

```text
原始传感器（各自时间戳、内参、TF）
  → TensorRT YOLO11-Pose / 8 角点
  → PnP + 同一台 RGB-D 的对齐深度几何
  → /br/vision/cuboid_poses
  → /br/world/tower_candidates（不可信候选）
  → /br/vision/full_tower_layers（需要真实三维完整观测生产者）
  → br_evidence_gate（层高、支撑、测量来源、RGB-D、顶面纯色向上）
  → /br/world/tower_verification_evidence
  → br_tower_verifier（V3 规则表、多帧一致）
  → /br/tower/observed（verified=true）
  → tower_monitor（与已建塔参考比较）→ /br/tower/events
  → event_dispatcher（Nav2 取消 ACK → 真实电控 STOP_HOLD ACK）
  → br_repair_manager（REPAIR_TOWER 操作请求）
  → /br/controller/command → MEIC USART → STM32
  → ReceiveData → /br/controller/feedback
  → 真实完成、物理反馈 + 修复后 3 帧同塔视觉核验
  → /br/mission/ack → 原任务从当前位置重新规划
```

特别注意：`top200` 识别类别、`RED_LEFT` / `RED_RIGHT` 图像方向，**都不是** V3 的实际 `RED_UP` / `BLUE_UP` 纯色朝上证明。完整测量的构件中心、层间支撑和顶面法向来自真实几何，不能由一个 2D bbox 推断后伪装成实测。

只有 `field/tower_rules.template.yaml` 按正式 V3 逐条检查、明确来源、填入合法层序后才可以把 `approved` 改成 `true`。否则验证器按设计拒绝启动。34 与 30 种分类差异不能靠改类别数解决。

目前修塔监督节点 `br_repair_manager` 默认 `enable_repair=false`；没有验证过电控协议和真实机构前 **不要手工改为 true**。具体安全合同见 [ReceiveData 映射](docs/CONTROLLER_RECEIVEDATA_MAPPING.md) 与 [修塔阶段机](docs/REPAIR_CONTROLLER_VISUAL_HANDSHAKE.md)。

## 6. 串口协议、速度与安全

串口由 `nvwa_br_usart` 唯一拥有，使用 `termios` 非阻塞收发，周期 **5ms / 200Hz**；四个独立帧头字节 `'M','E','I','C'`；**没有 CRC**。当前统一发送帧约 352 字节，8N1 的最低吞吐大于 704000 bit/s，故默认波特率 2000000，115200 绝不够。

旧版 `usart.zip` 的 `TRT/include/types.h` 不在上传包内，因此**旧 ReceiveData 的真实字段排列尚无法确认**。现在的新串口反馈结构属于临时映射，不代表 STM32 端已经能直接解析；在实机启用前必须逐字段对齐。STM32 的 `command_received`、`actuator_stopped`、`operation_completed`、`physical_result_verified` 要对应**真实测量状态**，不能用收到字节就自动置 1。

Nav2 取消不等于底盘驻停；控制权必须只有一个发布者；TR 遥控权优先；失去 TF、定位、相机、串口或视觉证据时必须拒绝继续执行。不更改你原有 CUDA / TensorRT 系统，不执行 `sudo apt autoremove`。

## 7. 一键启动、开机自启与日志

```bash
./scripts/run_br.sh vision                  # BR：视觉安全模式
./scripts/run_tr.sh                         # TR：Intel 本地视觉
./scripts/install_autostart.sh br install   # 仅在 BR 上
./scripts/install_autostart.sh tr install   # 仅在 TR 上
./scripts/install_autostart.sh br enable    # 在 BR 已验证之后选择启用
./scripts/install_autostart.sh tr enable    # 在 TR 已验证之后选择启用
systemctl --user start nvwa-br.service
journalctl --user -u nvwa-br.service -n 100 --no-pager
./scripts/stop_all.sh br
```

命令中的 BR/TR 系统服务只在对应电脑上安装和启动。无登录开机启动要由系统管理员另行设置 linger。服务默认**不控制物理底盘或机械臂**。查阅 [双机部署与 systemd](docs/DEPLOY_BR_TR.md)。

## 8. 测试、排错和待完成项

```bash
source /opt/ros/humble/setup.bash
colcon build --event-handlers console_direct+
source install/setup.bash
colcon test --packages-select nvwa_common --event-handlers console_direct+
colcon test-result --verbose
ros2 topic list | grep -E '^/br/|^/tr/'
```

排错建议：BR 推理失败先看 engine I/O shape 和 TensorRT/CUDA 版本；TR 失败先看 OpenVINO C++ Runtime、模型 `xml/bin` 和真实类别数；深度错位先检查 SDK Depth→Color、frame_id 和时间戳；修塔卡住先看 Nav2 cancel ACK、STM32 实际 STOP/REPAIR feedback、完整证据生产者有没有有效数据。

**目前仍需实现/验证**：①现场传感器 SDK 驱动 + 手眼标定 + 实测误差；②真实全层三维证据生产者（现有检查器不能代替测量）；③完整 BehaviorTree.CPP 自定义节点集与修塔、建塔、取放球调度；④Point-LIO、多特征全局定位、Nav2 地形和唯一控制仲裁；⑤真实 STM32 ReceiveData 布局与安全停机；⑥八塔整齐/错位和整场 rosbag 回归。这些项目不能因为有目录就标记为完成。

## 文档索引

- [Azure Kinect + D455 详细标定](docs/CALIBRATION_AZURE_D455.md)
- [八塔实测证据链](docs/TOWER_EVIDENCE_PIPELINE.md)
- [修塔电控 + 视觉确认](docs/REPAIR_CONTROLLER_VISUAL_HANDSHAKE.md)
- [ReceiveData 字段与接口](docs/CONTROLLER_RECEIVEDATA_MAPPING.md)
- [BR/TR 部署](docs/DEPLOY_BR_TR.md)
- [V6 TR/BR 视觉协同任务书](docs/V6_VISUAL_COORDINATION_TASK.md)
- [V6 组委会规则确认问题草稿](docs/V6_RULE_CLARIFICATION_DRAFT.md)
- [B53 双相机 TensorRT 模型路由](docs/B53_DUAL_CAMERA_TENSORRT.md)
- [TR 动态库存 Tag 清单](configs/tr_visual/inventory_tags.yaml)
- [四区灯带实测布局模板](configs/tr_visual/led_layout.template.yaml)
- [V5.0 完成度审计](docs/V5_GAP_AUDIT_20261124.md)
- [视觉运行手册](docs/BR_VISION_CHAIN_RUNBOOK.md)
- [全部设计说明](docs/ARCHITECTURE.md)
