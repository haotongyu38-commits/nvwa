# odom_accuracy_test

ROS 2 Humble 实车里程计精度测试工具。订阅 `nav_msgs/msg/Odometry`，第一个样本作为起点，实时输出前向位移、横向漂移、累计路径、累计航向变化，并可依据人工测量的真值计算误差。

## 编译

在工作空间根目录：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select odom_accuracy_test
source install/setup.bash
```

## 先确认里程计话题

```bash
ros2 topic list | grep -Ei 'odom|odometry'
ros2 topic info /red_standard_robot1/odometry -v
ros2 topic echo /red_standard_robot1/odometry --once
```

如果实际话题不是 `/red_standard_robot1/odometry`，运行时用 `--topic` 指定。

## 2 m 直线测试

地面用卷尺标出 2.000 m，机器人对齐直线起点，静止后运行：

```bash
ros2 run odom_accuracy_test odom_accuracy_test \
  --topic /red_standard_robot1/odometry \
  --distance 2.0 \
  --csv ~/odom_2m.csv
```

看到“起点锁定”后再开车。到 2 m 终点后停车，按 `Ctrl+C`，会输出距离误差、相对误差和横向漂移。

## 360° 原地旋转测试

```bash
ros2 run odom_accuracy_test odom_accuracy_test \
  --topic /red_standard_robot1/odometry \
  --angle 360 \
  --csv ~/odom_360deg.csv
```

顺时针如果里程计 yaw 为负，应使用 `--angle -360`。

## 不设真值，仅看漂移

```bash
ros2 run odom_accuracy_test odom_accuracy_test \
  --topic /red_standard_robot1/odometry
```

适合做“走一圈回到原点”测试：最终的起终点直线距离就是位置闭环漂移，累计航向变化与预期角度之差就是航向漂移。

## 建议实车测试

- 直线：1 m、2 m、5 m，各做正向 5 次；条件允许再反向 5 次。
- 旋转：+90°、-90°、+360°、-360°，各做 5 次。
- 闭环：矩形路线回到起点，记录最终位置漂移和航向漂移。
- 每次测试前先让机器人静止几秒，等 Point-LIO/TF 稳定后再启动测试节点。
- 真正的“精度”需要卷尺、地面标线、全站仪、动作捕捉等独立参考；不能拿同源 Point-LIO 和由它变换出来的 chassis odometry 互相对比当真值。
