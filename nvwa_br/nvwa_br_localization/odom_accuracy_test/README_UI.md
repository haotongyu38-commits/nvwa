# odom_accuracy_test v0.4 — 实车里程计大屏仪表盘

## 这版针对高分屏重做

不再把关键数据压成顶部几行小字。现在采用：

- 顶部 6 个超大数值卡：ODOM 状态、前向位移、横向漂移、实测/指令速度、距离误差、航向/角度误差。
- 中间大面积上帝视角 XY 轨迹。
- 右侧大号速度曲线与累计航向曲线。
- 底部三栏 ROS 状态：连接统计、关键节点、关键话题/服务。
- 大号按钮和真值输入框。
- 默认自动最大化。
- `--font-scale` 只用于额外微调；默认已经是大字。

## 依赖

```bash
sudo apt install python3-matplotlib python3-tk fonts-noto-cjk
```

## 编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select odom_accuracy_test
source install/setup.bash
```

## 启动

```bash
ros2 run odom_accuracy_test odom_accuracy_ui \
  --topic /red_standard_robot1/odometry \
  --cmd-topic /red_standard_robot1/cmd_vel
```

如果还要更大：

```bash
ros2 run odom_accuracy_test odom_accuracy_ui \
  --topic /red_standard_robot1/odometry \
  --cmd-topic /red_standard_robot1/cmd_vel \
  --font-scale 1.15
```

一般不建议直接上 1.5；这版基础字号已经比 v0.3 大很多。

## 使用

1. 确认顶部 `ODOM 状态` 为已连接并显示正常 Hz。
2. 点击 `归零 / 新测试`。
3. 点击 `开始采集`，下一帧 odom 自动作为局部原点。
4. 运行实车。
5. 到终点后点 `暂停`。
6. 输入距离或角度真值，点 `应用真值`。
7. 需要保存时点 `保存 CSV`。

CSV 默认输出到 `~/odom_accuracy_logs`。

## v0.5 3D Dashboard

- 主轨迹视图改为 Matplotlib 3D 坐标系，显示起点坐标系下 X / Y / Z 位移。
- 鼠标拖动可旋转三维视角，滚轮缩放；新增“重置视角”按钮。
- 当前机器人位置和车头朝向显示在三维轨迹中。
- 按钮改为低亮度暗灰/蓝灰配色，悬停不再高亮成白色。
- 默认 odometry 话题：`/odometry`。
- 默认控制速度话题：`/cmd_vel_controller`。

启动：

```bash
ros2 run odom_accuracy_test odom_accuracy_ui
```

也可以显式指定：

```bash
ros2 run odom_accuracy_test odom_accuracy_ui \
  --topic /odometry \
  --cmd-topic /cmd_vel_controller
```
