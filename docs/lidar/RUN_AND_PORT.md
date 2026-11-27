# 启动测试 & 移植到新机器

本文分两部分。第一部分是**现在这台机器上怎么跑起来测**，第二部分是**换到新的小电脑要装什么**。

依赖清单是从仓库里 62 个 `package.xml` 反推出来的（外部依赖 89 项，减去仓库自带的），
不是凭印象列的。

---

# 第一部分：现在这台机器上启动测试

## 0. 构建

```bash
cd /data/workspace/nvwa
source /opt/ros/humble/setup.sh
colcon build
source install/setup.bash
```

> 已经用 `/tmp/bm`、`/tmp/im` 构建过的话，注意 `source` 的应该是那套 install 前缀，
> 否则 `ros2 run` 找不到新包。

## 1. 配网卡（最容易漏的一步）

MID360 出厂 IP `192.168.1.185`，配置里本机要 `192.168.1.50`：

```bash
ip addr                                    # 看现在有没有 192.168.1.x
sudo ip addr add 192.168.1.50/24 dev <网卡名>
```

配完自检：

```bash
ros2 run nvwa_lidar_bringup lidar_netcheck.py --profile mid360
```

```
✗ 本机没有任何网卡覆盖 192.168.1.50，当前网卡：
  处理：sudo ip addr add 192.168.1.50/24 dev <网卡名>
✗ ping 不通 192.168.1.185
```

看到 `✓` 两项都过再往下。

## 2. 起雷达驱动

```bash
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py
```

换另一台雷达只改一个名字：

```bash
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=mid360_b
```

不确定名字对不对，先 dry run：

```bash
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=mid360 dry_run:=true
```

**不要**直接跑 `ros2 launch livox_ros_driver2 msg_MID360_launch.py`——
它把 `frame_id` 硬编码成 `livox_frame`，与本仓库 URDF 的 `front_mid360` 对不上。

## 3. 起里程计

另外开一个终端：

```bash
source /opt/ros/humble/setup.sh
source /data/workspace/nvwa/install/setup.bash       # 或你实际用的 install 前缀
ros2 launch nvwa_lidar_bringup br_lidar_odometry.launch.py use_sim_feed:=false
```

### 推荐：带 RViz 一起起（看得见才调得动）

`br_lidar_odometry.launch.py` 只算不看。调里程计时看不到点云和位姿，
等于闭着眼睛调。用这个：

```bash
ros2 launch nvwa_lidar_bringup odometry_view.launch.py
```

它做的事就是"`br_lidar_odometry` + RViz"，不改任何计算逻辑。RViz 里：

| 显示项 | 话题 | 看什么 |
|---|---|---|
| 白点 RegisteredScan | `/registered_scan` | 有没有跟丢、有没有重影 |
| 橙点 RawLidar | `/livox/lidar/pointcloud` | 原始点云对不对 |
| 红轴 Odometry | `/odometry` | 车在不在动、方向对不对 |
| TF | — | `odom→base_footprint` 链有没有断 |

固定坐标系是 **`odom`**。

```bash
# 只要计算，不弹窗
ros2 launch nvwa_lidar_bringup odometry_view.launch.py rviz:=false

# 没有实车，用合成数据验证链路
ros2 launch nvwa_lidar_bringup odometry_view.launch.py use_sim_feed:=true
```

### 关于 "RViz 里车不完整、有零件不显示"

不是 RViz 的问题，也不是 URDF 坏了。URDF 里有 **7 个 `revolute` 关节**：

```
front_left_wheel_joint   front_right_wheel_joint
rear_left_wheel_joint    rear_right_wheel_joint
gimbal_yaw_odom_joint    gimbal_yaw_joint    gimbal_pitch_joint
```

`robot_state_publisher` 只为**固定**关节发 `/tf_static`；可动关节的 TF 必须由
`/joint_states` 驱动。实车没有关节角测量，于是这 7 个 link 永远没有 TF，
RobotModel 就不画它们 —— 表现为"轮子、云台不见了"。`front_industrial_camera`
挂在 `gimbal_pitch` 下面，会跟着一起消失。

`odometry_view.launch.py` 因此额外起了一个
`nvwa_visual_joint_state_publisher`，把这些可动关节按 **0 位**持续发布，
让模型显示完整。

> **这些 0 位不是测量值**，只为了让 RViz 有得画。任何需要真实关节角的
> 功能都不能拿它当真值。节点启动时会自己打一条 warning 说明。
>
> **不影响里程计**：雷达 `front_mid360` 挂在 `chassis` 上，
> `chassis → base_footprint` 是 fixed 关节：
>
> ```
> front_mid360 --[front_livox_joint, fixed]--> chassis
> chassis      --[base_to_chassis, fixed]---> base_footprint
> ```
>
> 整条链跟上面这 7 个可动关节无关。`tests/layering/test_lidar_tf_chain.py`
> 把这条不变量钉死了：**谁把雷达挪到云台上，那条测试就会失败**，
> 因为那时占位零位就变成里程计的真实输入了。

不想补全（例如真车上有真实的关节角发布者）就关掉：

```bash
ros2 launch nvwa_lidar_bringup odometry_view.launch.py joint_states:=false
```

### 关于 `~~~~/.../point_lio/ doesn't exist`

启动时如果看到这一行：

```
[pointlio_mapping-2] ~~~~/home/oy/nvwa/nvwa_br/nvwa_br_localization/point_lio/ doesn't exist
```

**它不是"目录不存在"，也不影响里程计。** 这句来自
`point_lio/src/parameters.cpp` 的 `open_file()`：它要往 `<源码目录>/Log/`
写两个调试文本（`mat_out.txt`、`imu_pbp.txt`），目录不存在就 open 失败，
然后打印了 `ROOT_DIR` —— 而 `ROOT_DIR` 本身是存在的，所以这条信息很误导。

已修：补了 `point_lio/Log/.gitignore` 把目录留住（git 不跟踪空目录）。
仍看到这句说明克隆早于修复，`git pull` 后再试，或手动：

```bash
mkdir -p nvwa_br/nvwa_br_localization/point_lio/Log
```


## 4. 确认数据都到了（必做）

```bash
ros2 topic hz /livox/lidar      # 应该有 ~10 Hz
ros2 topic hz /livox/imu        # 应该有 ~200 Hz
ros2 topic hz /odometry         # 应该有 ~10 Hz
ros2 topic hz /aft_mapped_to_init
```

**`/odometry` 没有频率 = 不要往下测**，后面所有结果都是假的。

## 5. 测精度

### 方式 A（推荐）：用你自己写的 `odom_accuracy_test`

这个包在你 11-23 的基线提交里就有，且与 `ros_ws123/src/odom_accuracy_test`
**逐文件一致**（只差 `__pycache__`）——没有丢，也没有被谁改写。

它**不需要按回车**：收到第一帧里程计就锁定起点，Ctrl-C 时出报告。

**终端命令行版**：

```bash
ros2 run odom_accuracy_test odom_accuracy_test --topic /odometry --distance 2.0
```

**大屏仪表盘版**（可视化，你记得的那个）：

```bash
ros2 run odom_accuracy_test odom_accuracy_ui --topic /odometry
```

仪表盘需要这些依赖，没装会直接报 ImportError：

```bash
sudo apt install python3-matplotlib python3-tk fonts-noto-cjk
```

> 注意默认话题是 `/red_standard_robot1/odometry`，我们的是 `/odometry`，
> **一定要加 `--topic /odometry`**，否则什么都收不到。

| 方法 | 怎么做 | 参数 |
|---|---|---|
| 直线 | 卷尺量 2 m 直推 | `--distance 2.0` |
| 旋转 | 原地转一圈 | `--angle 360` |

### 方式 B：`nvwa_lio_accuracy`（多两种模式）

```bash
ros2 launch nvwa_lio_accuracy accuracy_test.launch.py method:=linear ground_truth_length_m:=5.0
```

**现在也是全自动的**：收到里程计即开始，静止 1.5 s 后自动结束出报告，
不需要按回车（之前按回车没反应是个 bug，已修，见下）。

| 方法 | 怎么做 | 真值 |
|---|---|---|
| `linear` | 卷尺量 5 m，直推到终点 | `ground_truth_length_m:=5.0` |
| `loop` | 3×2 m 矩形推一圈回起点 | 不用填（比闭环误差） |
| `rotation` | 原地转一整圈 | `ground_truth_yaw_deg:=360.0` |

方式 B 比 A 多的只有：闭环（`loop`）模式，以及 `mode:=plan` 打印 Nav2 路径。

> **回车 bug 说明**：旧版 `require_enter_key` 默认 `true`，且键盘线程
> 把 `select()` 的返回值丢掉就直接 `sys.stdin.readline()`。`ros2 launch`
> 给子进程的 stdin 不一定是可交互终端，`select` 判不可读时代码仍然去阻塞
> `readline()`，表现就是"按回车毫无反应"。现在：默认 `false`（自动模式），
> 且检测到 stdin 不是终端时会明确提示并自动降级。要手动控制用
> `ros2 service call /accuracy_test/stop std_srvs/srv/Trigger`。

### 转一圈测出 2° 误差怎么办

**先别改参数。** 2° 很可能不是里程计的错——人眼"转回原来朝向"的重复精度
本来就有 ±1°～±3°，跟待测的量在同一个数量级。

怎么把两者分开、三个能判定根因的实验（激光笔真值 / 多圈对比 / 转速对比），
以及"确认是里程计问题后按什么顺序查"：
**[YAW_ACCURACY_DIAGNOSIS.md](YAW_ACCURACY_DIAGNOSIS.md)**

多圈对比示例（最省事，先做这个）：

```bash
# 1 圈
ros2 launch nvwa_lio_accuracy accuracy_test.launch.py \
  method:=rotation ground_truth_yaw_deg:=360.0
# 3 圈，看报告里的"每 360° 折算误差"
ros2 launch nvwa_lio_accuracy accuracy_test.launch.py \
  method:=rotation ground_truth_yaw_deg:=1080.0
```


## 6. 建图

```bash
ros2 launch nvwa_lidar_bringup br_nav2.launch.py slam:=True
```

推着走一圈，用 slam_toolbox 建图。

## 7. 看规划路径怎么走

建完图、给 Nav2 设了目标点之后：

```bash
ros2 launch nvwa_lio_accuracy accuracy_test.launch.py mode:=plan
```

```
   #     累计(m)    段长(m)      航向     dx(m)     dy(m)      dyaw
   1     0.100     0.100    +0.0°   +0.100   +0.000     +0.0°
  21     2.100     0.100   +90.0°   +0.000   +0.100    +90.0°
--------------------------------------------------------------------------
 净位移   dx=+2.000 m  dy=+1.500 m  |Δ|=2.500 m
 转向     净航向变化=+90.0°  总转向量=90.0°
```

## 8. 一条必须知道的事

**`nvwa_chassis_velocity_gate` 没有被任何 launch 启动。** 所以现在 Nav2 的速度
直接走 `cmd_vel_nav2_result → fake_vel_transform → /cmd_vel → usart_bridge`，
定位不可信时的"拒绝运动"保护**默认没生效**。

纯观察测试（只看不下发目标）不受影响。真要上车跑导航前，得先确认这件事。

---

# 第二部分：移植到新的小电脑

## 第 0 步（最重要）：确认架构

```bash
uname -m
```

仓库里 Livox SDK 只有 **amd64** 的 `.so`：

```
nvwa_br/nvwa_br_localization/livox_ros_driver2/Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so
```

| 新机器 | 结果 |
|---|---|
| `x86_64`（NUC / 工控机） | 直接可用 |
| `aarch64`（Jetson / RK3588） | **链接必失败**，需先从 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) 源码编 arm64 版，放到 `lib/arm64/` |

这一条不确认，后面全白做。

## 第 1 步：系统

- Ubuntu 22.04
- ROS 2 Humble
- 不需要 `git-lfs`（本仓库没有 `.gitattributes`）

## 第 2 步：apt 依赖

**首选 rosdep**（新机器能联网的话最省事，不会漏）：

```bash
source /opt/ros/humble/setup.sh
cd /data/workspace/nvwa
rosdep install --from-paths nvwa_br tools nvwa_interfaces \
               --ignore-src --rosdistro humble -y
```

> 本机离线跑不通这道（rosdep 解析不了 `opencv`、`pcl`、`small_gicp` 等自定义 key，
> 会报 `Cannot locate rosdep definition`）。新机器联网后应当能过；
> 过不了就用下面的显式清单。

**显式清单**（离线时逐条装）：

```bash
sudo apt install -y \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-robot-state-publisher ros-humble-xacro \
  ros-humble-tf2-ros ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs \
  ros-humble-tf2-sensor-msgs \
  ros-humble-behaviortree-cpp-v3 ros-humble-laser-geometry \
  ros-humble-pluginlib ros-humble-message-filters \
  ros-humble-rviz2 ros-humble-rosbag2 ros-humble-diagnostic-msgs \
  ros-humble-std-srvs ros-humble-rclcpp-components ros-humble-rclcpp-lifecycle \
  ros-humble-ament-cmake ros-humble-ament-cmake-auto \
  libpcl-dev libeigen3-dev libopencv-dev libyaml-cpp-dev \
  libomp-dev libgtest-dev libgoogle-glog-dev libunwind-dev \
  python3-numpy python3-matplotlib python3-opencv python3-pytest
```

**纯雷达测试的最小集**（不跑视觉、不跑导航）只要：

```bash
ros-humble-pcl-ros ros-humble-pcl-conversions \
ros-humble-robot-state-publisher ros-humble-xacro \
ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
libpcl-dev libeigen3-dev libyaml-cpp-dev libomp-dev \
python3-numpy python3-pytest
```

## 第 3 步：pip 依赖

**`xmacro` 必须装**，否则 `br_lidar_odometry.launch.py` 生成 URDF 时会挂：

```bash
pip install xmacro
```

验证：

```bash
python3 -c "import xmacro; print(xmacro.__version__)"   # 本机为 1.2.1
```

## 第 4 步：源码依赖 `small_gicp`

**仓库里没有这个库**（`small_gicp_relocalization` 只是 ROS 包装，
`CMakeLists.txt` 里是 `find_package(small_gicp REQUIRED)`，FetchContent 被注释掉了）。

```bash
git clone https://github.com/koide3/small_gicp.git
cd small_gicp && mkdir build && cd build
cmake .. && make -j$(nproc) && sudo make install
```

验证：

```bash
ls /usr/local/lib/cmake/small_gicp/
```

不装的话 `small_gicp_relocalization` 直接构建失败。

## 第 4.5 步：Livox SDK 运行时库（干净机器必踩）

**症状**：驱动一启动就崩，`exit code -6`（SIGABRT）：

```
terminate called after throwing an instance of 'class_loader::LibraryLoadException'
  what():  Could not load library dlopen error: liblivox_lidar_sdk_shared.so:
           cannot open shared object file: No such file or directory
[ros2run]: Aborted
```

**根因**：vendored 的 `livox_ros_driver2/CMakeLists.txt` 用**绝对路径**链接
`Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so`，但**从不 install 它**。
colcon 编得出二进制，运行时 class_loader dlopen 组件库时找不到这个依赖。

**为什么开发机看不出来**：只要 `/usr/local/lib` 里碰巧有一份同名库
（以前装过 Livox SDK），`ldd` 就能解析，本地怎么跑都正常。干净的机器必崩。

**已修**：由 `nvwa_lidar_bringup` 自己装一份到 `<prefix>/lib`，
并由 `lidar_driver.launch.py` 把它前置进 `LD_LIBRARY_PATH`：

```
[NVWA] LD_LIBRARY_PATH 前置 /home/oy/nvwa/install/nvwa_lidar_bringup/lib
```

所以**用本仓库的 launch 启动就不会有问题**。

**如果绕过 launch 直接 `ros2 run`**，需要自己加：

```bash
export LD_LIBRARY_PATH=$HOME/nvwa/install/nvwa_lidar_bringup/lib:$LD_LIBRARY_PATH
```

**应急办法**（不想拉代码时）：把库拷到系统路径

```bash
sudo cp ~/nvwa/nvwa_br/nvwa_br_localization/livox_ros_driver2/Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so /usr/local/lib/
sudo ldconfig
```

> 这条只是临时绕过，治不了本——换机器、重新克隆又会犯。

**验证库能解析**：

```bash
ldd ~/nvwa/install/livox_ros_driver2/lib/liblivox_ros_driver2.so | grep livox_lidar_sdk
```

正常应指向 `.../nvwa_lidar_bringup/lib/liblivox_lidar_sdk_shared.so`。

---

## 第 5 步：这些仓库自带，**不要另外装**

免得装错版本冲突：

```
livox_ros_driver2          （含 amd64 的 Livox-SDK2 .so）
small_gicp_relocalization
sdformat_tools
pointcloud_to_laserscan
pb2025_nav_bringup
pb_nav2_plugins
pb_omni_pid_pursuit_controller
pb2025_robot_description
rmoss_gz_resources
terrain_analysis / terrain_analysis_ext
loam_interface
sensor_scan_generation
point_lio
```

## 第 6 步：构建与自检

```bash
cd /data/workspace/nvwa
source /opt/ros/humble/setup.sh
colcon build
source install/setup.bash

bash scripts/check.sh            # 依赖/接口/文档自检，退出码 0 才算过
bash scripts/check_hardware.sh br   # 看串口、相机、GPU 有没有认到
```

`check.sh` 里包含"install 目标自检"——它会抓出"本地有、仓库没有"的路径，
这类问题本地构建永远看不出来，只在干净检出时炸（我们踩过一次）。

## 第 7 步：网络

```bash
sudo ip addr add 192.168.1.50/24 dev <网卡名>
ping 192.168.1.185
```

换过网卡名的话，`config/lidar_profiles.yaml` 里不用改（只写 IP 不写网卡名），
但配置 JSON 里的 `host_net_info.*_ip` 必须与本机一致。

## 第 8 步：TensorRT（只有跑视觉才需要）

**引擎不能跨机器复制。** 它绑定 TensorRT 版本 + GPU 计算能力，Legion 上导出的
拿到新机器上加载必定失败（`kPLAN_MAGIC_TAG` 报错就是这个）。

新机器上重新导出：

```bash
bash scripts/export_br_fp16.sh /绝对路径/best.pt
```

会生成 `models/br/tower_pose/best.engine` 和同名 `.sha256`。

验引擎是否可用，用仓库自己的检查（它处理了 Ultralytics 可能加的前缀，
自己写的 Python 脚本没有这个回退）：

```bash
bash scripts/preflight.sh
```

## 第 9 步：移植后的验收顺序

1. `colcon build` 全过
2. `scripts/check.sh` 退出码 0
3. `ros2 run nvwa_lidar_bringup lidar_profile.py` 能列出 profile
4. `lidar_netcheck` 两项 ✓
5. 驱动起来看到 `/livox/lidar` 有 10 Hz
6. `br_lidar_odometry.launch.py` 起来看到 `/odometry` 有 10 Hz
7. 跑一次 `accuracy_test`（静止放着也会出结果，验证工具链通）

---

# 附：本次移植清单速查

| 类别 | 内容 | 哪里来 |
|---|---|---|
| 系统 | Ubuntu 22.04 | 装 |
| ROS | Humble | 装 |
| ROS 包 | 见第 2 步清单 | apt |
| pip | `xmacro` | pip |
| 源码 | `small_gicp` | GitHub 自己编 |
| 二进制 | Livox-SDK2 **仅 amd64** | 仓库自带 |
| 仓库自带 | 13 个第三方包 | git clone |
| 视觉 | TensorRT 引擎 | **必须在本机重导** |
