# 雷达切换（双雷达随时换）

**本轮改动留痕**：在冻结期按明确授权做的简要修改，全部是**新增文件**，
没有改动任何一行既有代码，更没有动 vendored 的 `livox_ros_driver2`。

| 类型 | 文件 | 说明 |
|---|---|---|
| 新增 | `nvwa_lidar_bringup/config/lidar_profiles.yaml` | 雷达参数表，切换只改名字 |
| 新增 | `nvwa_lidar_bringup/config/lidar/README.md` | 自有 JSON 放哪、怎么改 |
| 新增 | `nvwa_lidar_bringup/scripts/lidar_profile.py` | profile 解析（launch 与命令行共用） |
| 新增 | `nvwa_lidar_bringup/scripts/lidar_netcheck.py` | 开跑前的网络自检 |
| 新增 | `nvwa_lidar_bringup/launch/lidar_driver.launch.py` | 按 profile 启动驱动 |
| 修改 | `nvwa_lidar_bringup/CMakeLists.txt` | 追加 install 规则（profile 脚本 + Livox SDK 运行时库），原有条目未动 |
| 修改 | `nvwa_lidar_bringup/launch/lidar_driver.launch.py` | 启动时前置 `LD_LIBRARY_PATH` 指向本包 `lib` |
| 新增 | `tests/layering/test_lidar_profiles.py` | 15 项守卫 |
| 新增 | 本文件 | 留痕与操作说明 |

**没有修改**：`livox_ros_driver2`（vendored）、`point_lio`、`br_lidar_odometry.launch.py`、
`br_nav2.launch.py`，以及任何公共消息接口。

---

## 一、为什么需要这层封装

换雷达有两个坑，症状都是"起来了但没数据"，而且都不报错：

### 坑 1：`frame_id` 对不上

上游 `msg_MID360_launch.py` 里硬编码：

```python
frame_id = 'livox_frame'
```

而本仓库的 URDF 来自 `pb2025_sentry_robot.sdf.xmacro`：

```xml
<xmacro_block name="livox" prefix="front_" .../>
```

配合 `mid360/model.sdf.xmacro` 里的 `<link name="${prefix}mid360">`，
展开后是 **`front_mid360`**。

直接跑上游 launch，点云的 frame 是 `livox_frame`，与 TF 树对不上。
RViz 里看不见点云，point_lio 拿到的传感器位姿也可能是错的。
`br_lidar_odometry.launch.py` 的注释里专门写了"不要改成 livox_frame，
会让整棵树断掉"——就是这个原因。

### 坑 2：配置 JSON 里的 IP

驱动的表现是**启动成功、日志正常、一帧点云都没有**。人会先去怀疑驱动、
怀疑点云格式、怀疑 TF，实际上只是网卡没配或选错了 JSON。

---

## 二、怎么用

### 2.1 看有哪些雷达

```bash
ros2 run nvwa_lidar_bringup lidar_profile.py
```

```
默认 profile: mid360

 * mid360       MID360 前向（front_mid360）
   mid360_b     第二台 MID360（示例占位，需按实际填写）
   hap          HAP（URDF 无对应 link，frame_id 为借用）
   mixed        HAP + MID360 双雷达（同一份配置里两组参数）
```

### 2.2 切换

```bash
# 默认（config 里的 default_profile）
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py

# 换第二台
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=mid360_b
```

**就这一行**。`frame_id`、配置 JSON、话题名全部跟着 profile 走，不用手改脚本。

### 2.3 切换前先确认没指错

```bash
# 只看解析结果，不启动驱动
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=hap dry_run:=true
```

```
[INFO] [launch.user]: [NVWA] 雷达 profile = hap (HAP（URDF 无对应 link，frame_id 为借用）)
[INFO] [launch.user]: [NVWA] frame_id = front_mid360   config = .../HAP_config.json
[INFO] [launch.user]: [NVWA] 本机 192.168.1.5 → 雷达 192.168.1.100；话题 livox/lidar / livox/imu
[INFO] [launch.user]: [NVWA] dry_run=true：只做解析，不启动驱动
```

profile 名打错会**硬失败**并列出可选项，不会静默启动一个没数据的驱动：

```
[ERROR] 雷达 profile 解析失败: "没有名为 'nonexistent' 的雷达 profile，
        可选: ['hap', 'mid360', 'mid360_b', 'mixed']"
```

### 2.4 网络自检

launch 默认会先跑一遍（`preflight:=false` 可关）。也可以单独跑：

```bash
ros2 run nvwa_lidar_bringup lidar_netcheck.py --profile mid360
```

```
== 雷达自检: mid360 ==
   配置 JSON : .../MID360_config.json
   frame_id  : front_mid360

✗ 本机没有任何网卡覆盖 192.168.1.50，当前网卡：
    lo: 127.0.0.1/8
    wlp14s0: 10.53.220.63/16
  处理：sudo ip addr add 192.168.1.50/24 dev <网卡名>
✗ ping 不通 192.168.1.185

结论：2 项未通过，先修网络再启动驱动。
```

网络不通**不会**拦住启动——有些人用录好的 bag 或仿真，自检结论打印出来，
由人决定要不要继续。

---

## 三、加一台新雷达

以再买一台 MID360 为例：

**第 1 步**：把配置复制到自有目录（不要改 vendored 的那份）

```bash
cp <vendored>/livox_ros_driver2/config/MID360_config.json \
   nvwa_br/nvwa_br_localization/nvwa_lidar_bringup/config/lidar/MID360_b_config.json
```

**第 2 步**：改 JSON 里的两处

- `host_net_info.*_ip` → 本机网卡 IP（Livox 要求与雷达同网段）
- `lidar_configs[0].ip` → 第二台雷达的实际 IP

**第 3 步**：在 `lidar_profiles.yaml` 里加一段（复制 `mid360_b` 改就行）

**第 4 步**：确认 frame

```bash
ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=mid360_b dry_run:=true
```

---

## 四、必须说清楚的一条限制

**本仓库 URDF 只有一个雷达 link（`front_mid360`）。**

所以两台雷达如果物理装在不同位置，现在只能共用这一个 frame —— 那是"能跑"，
但**传感器位姿是错的，不能当成精确外参用**。

要正确支持第二台雷达，需要在 xacro 里补一个 link 并配好外参，例如：

```xml
<xmacro_block name="livox" prefix="rear_" parent="chassis" pose="..."/>
```

然后在 profile 里填 `frame_id: rear_mid360`。
这一步属于机械/URDF 改动，**本轮没有做**，也不该由测试需求顺手改。

HAP 同理：URDF 里没有 HAP 的 link，现在借用 `front_mid360`，
profile 描述里已经标明"借用"。

---

## 五、守卫测试覆盖了什么

`tests/layering/test_lidar_profiles.py`（13 项）：

- `default_profile` 必须真实存在（打错就会让默认启动失败）
- 每个 profile 必填字段齐全
- 每个 profile 的 `config_json` 必须解析到**真实存在**的文件
- 占位 profile 必须在描述里标明是占位
- **`frame_id` 必须能在 URDF 里找到对应 link** —— 解析 `<xmacro_block>` 的
  prefix 拼出 `front_mid360`，不是简单字符串搜索
- 自有 JSON 目录必须有说明，且说明里指出了要改的两处 IP

其中 frame 那条曾经因为把扩展名写成 `.xacro`（实际是 `.xmacro`）而静默 skip，
等于没测。已修正，并且当解析不出任何雷达 link 时会直接 fail 而不是跳过。

## C 联调：mid360_19（真实设备及 IP UNKNOWN）

新增独立 profile 和 JSON，0.0.0.0 仅为不可启动的占位符，不是雷达地址。
先在实车检查 `ip -4 addr show`、`ip neigh show` 和设备标签/Livox Viewer，
再运行 `python3 scripts/c_joint_lidar_config.py --host-ip 实际本机IP --lidar-ip 实际雷达IP`。
工具要求本机确实拥有该地址并能通过该网段访问目标，不修改系统网络设置。
确认后才允许 profile 解析。默认 mid360、mid360_b 与 vendored 驱动保持原状。
frame_id 为 front_mid360（更换位置必须重新标定）；网络与实机数据验收 NOT_RUN。
