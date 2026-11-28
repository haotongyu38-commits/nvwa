# NVWA 固定定位码 + TR 动态状态码（C++）

复用用户上传 april_ws 的 Isaac ROS CUDA tag36h11 原始检测 `/tag_detections`，不复制/更改原工作区，不启动额外检测器。原 Python CSV 桥仅历史对照。本包 TR sender 和 BR receiver 均 C++17。仅光学观察，没有 TR→BR DDS/串口软件链接。须以比赛最终规则许可为准。

## ID 分区
- 固定车体码 90；安装在 TR 刚性车体上，不在屏幕动态显示。
- 100..163 保留原 nvwa_br_tr_observer 库存协议，不修改。
- 200..519：8 状态 × 20 合法库存组合 × 2 心跳相位。
- 白屏不编码；禁止把未知当空库存。
- 合法红/蓝/顶各0..3且合计<=3，沿用原库存约束。状态 IDLE/COLLECTING/CARRYING/AT_TRANSFER/PLACED/COMPLETED/FAULT/STONE_READY 是事实报告，非 BR 指令。数量表示当前携带库存，不代表已完成数量；完成事件由 TR 本地任务/STM32 确认。
- ID=200+2*(20*stage+inventory_index)+phase；库存以 red、blue、top 升序遍历合法组合。phase 每500ms翻转。BR 3 帧、80ms、同状态相位切换后才报告 VALID；300ms无新帧或1500ms无相位切换失效。不是密码认证或物理完成证明。

## 启动
在各自机器 source ROS2 Humble；BR 另 source 已运行的 Isaac ROS overlay。不要把 TR/BR 放到同一运行时 DDS 域。
```bash
colcon build --symlink-install --packages-select nvwa_optical_tag
source install/setup.bash
```
若无 Isaac ROS interfaces，仅构建 TR sender；BR 必须看到 receiver 可执行文件。此包不修改现有 B54 相机窗口或主链路。

TR（先根据实物串口屏编辑 config/optical.yaml）：
```bash
ros2 run nvwa_optical_tag tr_optical_sender --ros-args --params-file nvwa_optical_tag/config/optical.yaml
```
TR 本机任务节点或 STM32 接收适配器定期（建议10Hz）发布 `/tr/local/optical_state` std_msgs/String：
```bash
ros2 topic pub -r 10 /tr/local/optical_state std_msgs/msg/String "{data: 'STATE=PLACED;RED=1;BLUE=0;TOP=1'}"
```
仅为人工联调样例。实际 TR 完成事件接口未提供，不能由检测框自动冒充完成。输入750ms失效即要求白屏；硬件死机不能保证白屏，所以 BR 心跳失效。

BR（保持原 AprilTag detector 正常运行，只订阅其原始 typed detections）：
```bash
ros2 run nvwa_optical_tag br_optical_receiver --ros-args --params-file nvwa_optical_tag/config/optical.yaml
ros2 topic echo /br/vision/optical_state_string
```
CameraInfo 必须与检测同帧、同光学坐标、同像素网格（上传工程 max_350 是320x240；实际若切换640x480须修改 YAML）。固定 tag 先输出像素偏移诊断；默认不发布位姿。实测黑边长、完成相机标定、核验 Isaac corners 的物理编号并配置 corner_order 后，才设 fixed_pose_calibrated=true。IPPE_SQUARE 保留正深度解、重投影<=2px、双解差>=0.2px；相机到固定码的 PoseStamped 是局部相对观测，不是底盘对齐指令。诊断必须伴随使用，过期即失效；车体外参与对接目标偏移需另外标定。不发布 TF 或电机控制。

## 串口屏（待实际型号确认）
先用已有带 aruco 模块的 OpenCV Python 环境生成资源（仅离线）：
```bash
python3 nvwa_optical_tag/tools/generate_assets.py
```
将 pic_000..pic_320 按序导入 TJC/Nextion HMI 图片资源，固定图片控件 pic0，确保 0..320 实际资源号一致，白色静默区完整，不拉伸。fixed_090.png 打印用于刚性定位。若资源号不同，修改 YAML first_picture_id/blank_picture_id；非 TJC/Nextion 需替换串口适配器。默认 serial_enabled=false，不会打开未知设备。协议采用 pic0.pic=N + FF FF FF；写入内核不代表屏幕已确认绘制。BR 相位变化只能证明画面变化，不能证明物理任务完成。串口屏分辨率、刷新、亮度、反光和最远识别距离均需实测。

## 代码来源和边界
使用上传工程的 OpenCV DICT_APRILTAG_36h11 资源生成方式与 Isaac ROS 原生检测消息；不移植其 Python 运行桥。C++ 协议/时序为本工程新增。OpenCV IPPE 位姿与 ROS2 rclcpp；未部署实际串口屏，未完成 ROS 构建、固定码外参或 C 线世界模型消费。所有输出只读。

TR 当前 OpenVINO 节点只发布 /tr/vision/detections，并无已确认任务完成/STM32 ACK 接口。本包的 /tr/local/optical_state 是明确的本机接入边界，尚未自动连接真实完成事件。ROS 2 消息接收方要求使用独立 DDS 域，屏幕通信仅在 TR 本地。新增启动脚本只启动对应节点，不启动第二个相机或 detector。BR 连续收到无匹配 CameraInfo 的新检测也不能延长旧的已匹配观测有效期。

## 无下位机：原 CSV 双码联调
从用户提供的 april_ws 原样保存 config/messages.csv（ID 0、1、2、3，含带逗号的 quoted payload），可编辑其两列、按行序循环。TR OpenCV C++ 窗口同时显示固定 ID90 与当前动态 ID，每10秒切换一次，不调用串口、不需要 STM32。BR 与现有 B54 箱体识别同时启动，Isaac CUDA detector 复用 D455 彩色图和 CameraInfo，无第二个驱动。运行 `bash scripts/b54_optical_demo.sh br`、另一终端 `bash scripts/b54_optical_demo.sh tr`。配置在 config/csv_demo.yaml；TR 独立域22，BR 读取原 bringup 域。BR 终端打印完整原 CSV 字符串与固定码像素偏移；只发 /br/vision/optical_demo_string，不发布正式状态，不执行 CMD=GO/STOP。CSV 测试不要求心跳，只要求同帧有效识别共识；正式 sender/receiver 的心跳与位姿门控保持不变。测试屏上固定码尺寸未实测，故本模式禁用 PnP，仅做像素对齐。BR 必须先 source 已安装 Isaac ROS overlay，OpenCV aruco/highgui 可用才构建 TR 窗口。相机配置分辨率变更时同步修改 csv_demo.yaml。无 GUI 修改或实机验收声明。

首次联调（现有 B54 箱体工程已编译且 Isaac ROS 环境已 source）：`bash scripts/b54_optical_demo.sh build`。以后仅启动 br 与 tr，无需反复编译。诊断独立为 `/br/diagnostics/optical_demo`；正式串口模式继续使用 `/br/diagnostics/optical_tag`。本模式不提供屏幕存活心跳，固定码仅像素对齐，不发布位姿或控制；同机测试仍需真实 D455 拍摄屏幕，而不是 DDS 直接传输 CSV 字符串。