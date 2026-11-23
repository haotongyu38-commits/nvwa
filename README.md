# NVWA — MEIC 双机器人 C++17 工程

所有正式生产算法、ROS 2 节点采用 **C++17 / rclcpp / ament_cmake**，Launch 采用 XML。

- `nvwa_common`: C++17 Eigen 几何、球体拟合、区域包含、塔变化和抢占调度、路径规划
- `nvwa_interfaces`: ROS 2 msg/action
- `nvwa_br/nvwa_br_monitor`: 塔的静态参考 TF、动态实际观测 TF、事件检测
- `nvwa_br/nvwa_br_meic_logo`: BR 观察 TR 标志，MEIC LOGO 单目 PnP（无电机控制）
- `nvwa_br/nvwa_br_tensorrt`: TensorRT 10 C++ YOLO11-Pose 推理，GPU 上可选编译
- `nvwa_br/nvwa_br_pose_fusion`: 8 角点 + 对齐深度图的 C++ ROS 2 位姿融合
- `nvwa_br/nvwa_br_world`: map 坐标下八塔的长期候选 ID 与构件轨迹
- `nvwa_br/nvwa_br_mission`: 塔变化事件、带序号的取消/驻停/修复/重新规划协商
- `nvwa_br/nvwa_br_usart`: 5 ms (200 Hz) Linux 串口桥接，帧头四字节 `'M' 'E' 'I' 'C'`，无 CRC，聚合 BR 数据并接收 STM32 反馈
- `field`: 待核实的 V3 场地几何数据
- `research/r7_reference`: 历史 R7 C++ 源码
- `research/r8_reference`: 历史 R8 Python 实验文件，仅作参考，不运行

MEIC LOGO 单目 PnP 只由 BR 运行。TR 和 BR 分别安装小电脑；Azure Kinect 与 D455 都在 BR；TR 由遥控器驾驶，可选单目相机。两个机器人比赛时不互通数据。

```bash
source /opt/ros/humble/setup.bash
colcon build
colcon test --packages-select nvwa_common
colcon test-result --verbose
source install/setup.bash
ros2 launch nvwa_br_monitor tower_monitor.launch.xml
ros2 launch nvwa_br_meic_logo br_meic_logo.launch.xml
ros2 launch nvwa_br_pose_fusion br_pose_fusion.launch.xml
```

TensorRT C++ 推理节点已写好，但必须在 BR NVIDIA 小电脑上用真实 engine 编译和验证；Nav2 动作取消、机械执行与完整行为树仍未接上，不能直接让机器人自主运动。详细状态见 docs/STATUS.md。

## BR 串口（默认不连接）

```bash
ros2 launch nvwa_br_usart br_usart.launch.xml \\
  enable_serial:=true \\
  device:=/dev/serial/by-id/你的串口设备 \\
  baud:=2000000
```

发送周期 5 ms，不含 CRC。协议见 `docs/SERIAL_WIRE_FORMAT.md`，旧 usart.zip 对照见 `docs/USART_MIGRATION_AUDIT.md`。未验证 STM32 接收格式和真实速度前，`allow_velocity_data=false` 保持不变。
