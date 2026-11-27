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

---

## nvwa 定制（2026-11-27，留痕）

针对"下边一大堆东西""按回车没反应""358° 看不出误差"的实测反馈做的修改。
改动集中在 `odom_accuracy_ui_node.py` 与 `odom_accuracy_test_node.py`，
**没有删除任何原有测量能力**。

### 1. 标题与观感

- 窗口标题与顶部大标题统一为 **`MEIC_nvwa 雷达精度测试`**（常量 `UI_TITLE`）。
- 底部原来三块面板（ROS 连接统计 / 关键节点 / 关键话题服务）信息互相重复，
  压成**一条状态栏**，省下来的显示行全部还给三维轨迹图。
  状态栏只留：里程计话题与连接状态、频率与时延、指令话题状态、采集模式、
  当前提示、快捷键提示。

### 2. 开始测试的三种方式

| 方式 | 操作 |
|---|---|
| 自动 | **launch 后 5 秒**内没有任何操作，自动归零并开始采集（`AUTO_START_DELAY_S`） |
| 键盘 | `[空格]` 或 `[回车]`：未采集时归零并开始；采集中则暂停 |
| 按钮 | 原来的「开始采集 / 暂停 / 归零」按钮都可以继续用 |

其他快捷键：`[R]` 归零，`[P]` 暂停。

### 3. 角度误差：方向感知 + 误差当主数字

以前卡片第一行是"已转角度"（例如 `+358.0°`），误差缩在第二行小字里，
一眼看不出差在哪；而且**逆时针**转一圈会算出 `-718°` 这种垃圾值。

现在：

- 第一行直接是**误差**：`+358.0°` → 显示 **`-2.0°`**；
- 第二行是 `已转 +358.0° 顺时针`；
- **转向自动识别**：实测转角为负时按 `-目标` 比较，逆时针 `-358.0°`
  得到 `+2.0°`，不会再出现 `-718°`；
- 按阈值染色：`≤2°` 绿 / `≤5°` 黄 / 更大红（`ANGLE_ERR_GOOD_DEG`、
  `ANGLE_ERR_FAIR_DEG`）。距离误差同法按百分比染色
  （`DIST_ERR_GOOD_PCT`、`DIST_ERR_FAIR_PCT`）。

> 误差的符号含义：负 = 少转，正 = 多转（在同一旋转方向下比较）。

### 4. 大屏起不来时

`numpy.core.multiarray failed to import` 之类的报错与界面无关，
是本机 matplotlib/numpy 版本冲突，修环境即可。
不依赖图形界面的测量用命令行版：

```bash
ros2 run odom_accuracy_test odom_accuracy_test --topic /odometry --distance 2.0
```
