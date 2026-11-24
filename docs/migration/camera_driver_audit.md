# 相机驱动审计：Azure Kinect（k4a）启动链、实测吞吐、RGB-D 对齐与同步

> **摘要**：R7/R8 的相机都是 **Azure Kinect DK**，实际驱动是**工作空间外置**的
> `/data/RGBD/azure_kinect_ws/src/azure_kinect_ros_driver`（@`6ffb95a5`），R7 内的 `drivers/` 只是镜像。
> 帧率有两个互不相同的证据等级：R8 有 **500 帧逐帧原始数据**（驱动交付 RGB **15.09 Hz** / Depth **15.06 Hz**，720P@15fps），
> R7 的 1–3 Hz 只有**文档记录、无原始 csv**。新工程必须先重做一次「驱动自检 + 原始数据留档」，不得直接引用任何一方的数字当结论。

---

## 0. 证据头

| 项 | 值 | 获取命令 |
| --- | --- | --- |
| R7 `nvwa_vision` HEAD | `7b176a05ff46d915628787916b7c2a8ff8da147c`（分支 `integration/w1`，2026-11-22 16:23:29 +0800） | `git -C /data/workspace/nvwa_vision rev-parse HEAD` |
| R7 未提交条目数 | **196** | `git -C /data/workspace/nvwa_vision status --porcelain \| wc -l` |
| R8 `nvwa_update` HEAD | `716dd040354c08a015f662d145b7059a557ed2c8` | `git -C /data/workspace/nvwa_update rev-parse HEAD` |
| R8 未提交条目数 | **8** | `git -C /data/workspace/nvwa_update status --porcelain \| wc -l` |
| 外置驱动 HEAD | `6ffb95a56ee175e5020b5ee5983d7230befbb176` "Support humble (#257)"，2022-11-28 | `git -C /data/RGBD/azure_kinect_ws/src/azure_kinect_ros_driver log -1` |
| k4a SDK | 源码 `/data/RGBD/Azure-Kinect-Sensor-SDK` @ `v1.4.2-3-g5f798909`；已装库 `/usr/local/lib/libk4a.so.1.4.0` | `git describe --tags`；`find / -name "libk4a*"` |
| 审计时间 | 2026-11-23T18:37:26+08:00 | `date -Iseconds` |
| 审计方式 | 只读：仅 `read`/`grep`/`git log`/`python3` 重算；**未启动相机、未运行任何 `ros2` 命令** | — |

> 本轮唯一执行过的「实测」是 §2.1 对 R8 已有原始数据的**离线重算**。
> 凡是写「已实测」的地方，都指向一份**仓库内可复算的文件**；本轮自己没有采集任何新数据。

---

## 1. 相机型号与驱动链（真实路径）

### 1.1 型号与识别

| 项 | 值 | 证据 |
| --- | --- | --- |
| 型号 | Azure Kinect DK | `nvwa_vision/docs/audit/w1_c1_camera_throughput.md:1`、`nvwa_update/r8/capture/kinect_up.sh:3` |
| USB VID:PID | `045e:097c`（深度）/ `045e:097d`（4K 彩色） | `nvwa_vision/tools/start_vision.sh:174`：`lsusb \| grep -qE '045e:097[cd]'`；`w1_c1_camera_throughput.md:134-135` 给出两个设备节点 `2-2.1`(097d) / `2-2.2`(097c) |
| 两路设备挂在同一 USB Hub | `Bus 02 Port 2 → Hub → Dev 43/44`，各 5000M | `w1_c1_camera_throughput.md:91` |

### 1.2 ROS 包与驱动来源

| 项 | 值 | 证据 |
| --- | --- | --- |
| ROS 包名 | `azure_kinect_ros_driver` | `nvwa_vision/src` 无此包；`git -C /data/RGBD/azure_kinect_ws/src/azure_kinect_ros_driver describe` 可得，驱动源码 `package.xml:7` 下同 |
| 驱动包版本 | `0.9.0`，MIT，作者 Microsoft | `nvwa_vision/drivers/azure_kinect_ros_driver/package.xml:8,12` |
| 对 SDK 的依赖声明 | `<depend>K4A</depend>`（无最低/最高版本约束） | `nvwa_vision/drivers/azure_kinect_ros_driver/package.xml:29` |
| **实际使用的驱动工作空间** | `/data/RGBD/azure_kinect_ws`（可用环境变量 `NVWA_K4A_WS` 覆盖） | `nvwa_vision/tools/start_vision.sh:36`：`DRIVER_WS="${NVWA_K4A_WS:-/data/RGBD/azure_kinect_ws}"`；`nvwa_update/r8/capture/kinect_up.sh:48`：`for ws in "${NVWA_K4A_WS:-}" /data/RGBD/azure_kinect_ws "$HOME/azure_kinect_ws"` |
| R7 仓内的 `drivers/azure_kinect_ros_driver` | 是上述外置驱动的**镜像**：`diff -rq` 仅 `CMakeLists.txt:119` 不同（`RUNTIME DESTINATION bin` vs `lib/${PROJECT_NAME}`）与 `.git` 有无 | `diff -rq /data/RGBD/azure_kinect_ws/src/azure_kinect_ros_driver /data/workspace/nvwa_vision/drivers/azure_kinect_ros_driver` |

> **结论（驱动链）**：`/opt/ros/humble` + `/data/RGBD/azure_kinect_ws/install/setup.bash` + `nvwa_vision/install/setup.bash`
> 三段 source 是硬前置（`start_vision.sh:284-288`）。R7 的 `drivers/` 目录**不参与运行**，
> 只用于 `start_vision.sh:238-243` 之外的参考；真正被 `ros2 launch` 找到的是外置工作空间那个。

### 1.3 launch 文件与启动方式

| 用途 | 路径 | 关键参数 |
| --- | --- | --- |
| launch 文件（唯一） | `/data/RGBD/azure_kinect_ws/src/azure_kinect_ros_driver/launch/driver.launch.py`（R7 镜像同路径 `drivers/azure_kinect_ros_driver/launch/driver.launch.py`） | 见下 |
| launch 默认值 | `depth_mode=WFOV_UNBINNED`(:62)、`depth_unit=16UC1`(:66)、`color_format=bgra`(:74)、`color_resolution=1536P`(:78) | `driver.launch.py` |
| launch 副作用 | 启动时把 `urdf/azure_kinect.urdf.xacro` 转成 `urdf/azure_kinect.urdf` 写进 **install 目录**，并 remap `robot_description → azure_description` | `driver.launch.py:15-48` |
| R7 启动命令 | `ros2 launch azure_kinect_ros_driver driver.launch.py color_resolution:="$RES" point_cloud:=... rgb_point_cloud:=...` | `nvwa_vision/tools/start_vision.sh:302-304` |
| R7 默认 `RES` | `1536P`（`start_vision.sh:44`） | 同文件 |
| R7 消费话题 | `/rgb/image_raw`、`/depth_to_rgb/image_raw`（**不是** `/depth/image_raw`）、`/rgb/camera_info` | `start_vision.sh:39-41`，注释在 `:40` |
| R8 启动命令 | `ros2 launch azure_kinect_ros_driver driver.launch.py color_resolution:=720P fps:=15 depth_mode:=WFOV_UNBINNED point_cloud:=false rgb_point_cloud:=false` | `nvwa_update/r8/capture/kinect_up.sh:107-109` |

### 1.4 两条必须遵守的驱动约束（都有现场踩坑记录）

1. **`point_cloud` 与 `rgb_point_cloud` 必须同时给 `false`**。只关前者，驱动以 `Incompatible options` 拒绝启动相机。
   证据：`nvwa_vision/tools/start_vision.sh:300-301`、`nvwa_update/r8/capture/kinect_up.sh:12-14`、
   `w1_c1_camera_throughput.md:216-218`。
2. **同一时刻只允许一个驱动进程**。两个进程抢同一 USB 设备时 SDK 不报"设备忙"，而是返回 nil capture 并 core dump。
   证据：`kinect_up.sh:18-23` 与 `:71-103`（`existing_driver()` 拒绝重复启动）、`w1_c1_camera_throughput.md:170-179`。
3. **收尾必须用 SIGINT，禁止反复 `kill -TERM`**。证据：`w1_c1_camera_throughput.md:178-179,214`、
   `start_vision.sh:118-124`（SIGINT → 等 8 s → SIGTERM → 等 4 s → SIGKILL 的逐级升格）。

---

## 2. 实测帧率证据

### 2.1 R8：逐帧原始数据（证据等级 = **原始数据，可复算**）

来源：`nvwa_update/r8/raw/sessions/{S01_R_001,S03_TOP_001}/frames.jsonl`（每行一帧，含 `rgb_stamp`/`depth_stamp`/`sync_dt_ms`/`frame_age_ms`）
+ 同目录 `manifest.json`（含 `counts.received_rgb` 等计数器）。
**这不是文档记录，是原始数据的离线重算**，任何人可用下面的脚本复现。

采集条件（`manifest.json` 的 `camera` / `timing` 字段）：

| 项 | 值 |
| --- | --- |
| 彩色 | `bgra8`，`1280×720` |
| 深度 | `16UC1`，`1280×720`，单位 mm，`depth_aligned_to_color: true` |
| 驱动参数 | `720P @ 15 fps`，`depth_mode=WFOV_UNBINNED`，点云关闭（`kinect_up.sh:107-109`） |
| 保存策略 | `target_hz=5.0`（`interval_s=0.2`），质量门 `min_ratio 0.40 / max_ratio 0.72` |

| 指标 | S01_R_001 | S03_TOP_001 | 说明 |
| --- | --- | --- | --- |
| **驱动交付率 RGB** | **15.087 Hz**（2545 条 / 168.69 s） | **15.079 Hz**（2507 条 / 166.26 s） | 由 `counts.received_rgb ÷ stats.duration_s` 算得，**几乎等于请求的 15 fps** |
| **驱动交付率 Depth** | **15.063 Hz**（2541 / 168.69） | **15.073 Hz**（2506 / 166.26） | 同上 |
| 落盘帧数 | 500 | 496 | `counts.captured` |
| 落盘有效节拍 | 2.989 Hz | 3.052 Hz | `(帧数-1)/stamp跨度`；**这是被 `target_hz=5` + 质量门筛过后的结果，不是驱动帧率** |
| 门控跳过 | 344 | 336 | `counts.gate_skipped` |
| RGB 帧间隔 p50 | 200.098 ms | 133.365 ms | 落盘帧间隔 |
| RGB 帧间隔 p95 / max | 800.845 / 6335.796 ms | 800.681 / 54691.306 ms | S03 的 54.7 s 是一次人为停机 |
| 间隔 >1 s 的比例 | **25 / 499（5.0%）** | 23 / 495（4.6%） | 落盘帧层面 |
| `sync_dt_ms`（RGB↔Depth） | p50 **0.056** / p95 0.078 / **max 0.089 ms** | p50 0.056 / p95 0.078 / max 0.089 ms | 对齐深度与彩色几乎同刻 |
| `frame_age_ms`（收帧 − stamp） | p50 44.4 / p95 63.1 / max 112.3 | p50 37.15 / p95 60.9 / max 85.0 | 订阅端到落盘的龄期 |

复算命令（本轮实际执行，无新采集）：

```bash
cd /data/workspace/nvwa_update/r8/raw/sessions
python3 - <<'PY'
import json, statistics as st
for sess in ['S01_R_001','S03_TOP_001']:
    rows=[json.loads(l) for l in open(f'{sess}/frames.jsonl')]
    m=json.load(open(f'{sess}/manifest.json'))
    rs=[r['rgb_stamp'] for r in rows]
    d=m['stats']['duration_s']
    print(sess, 'driver RGB Hz =', m['counts']['received_rgb']/d,
          'driver Depth Hz =', m['counts']['received_depth']/d,
          'sync max =', max(r['sync_dt_ms'] for r in rows))
PY
```

> **重要边界（不许误读）**：`15.09 Hz` 是**驱动交付率**；`2.99 Hz` 是**落盘率**。
> 两数不是矛盾，是两个不同的量。把 `2.99 Hz` 说成"驱动只有 3 Hz"是错的，
> 把 `15.09 Hz` 说成"抓取链路能达到 15 Hz"同样是错的——落盘瓶颈在 `target_hz` 与质量门，
> 而那两者是**可配置的采集策略**，不是硬件能力。

### 2.2 R7：只有文档记录（证据等级 = **文档记录，无原始 csv**）

来源 `nvwa_vision/docs/audit/w1_c1_camera_throughput.md`。**该文档没有附带任何原始 csv/jsonl**，
本轮在 R7 内搜索 `*throughput*` / `*perf_depth*` / `reports/**` 未找到对应的逐帧数据文件，
`reports/*/camera_info.json` 只有内参。因此下表只能标为**文档记录**。

| 阶段 | 配置 | RGB | Depth | 文档行 |
| --- | --- | --- | --- | --- |
| A（仅驱动，60 s） | 1536P @ fps=5，点云开 | 170 帧 / **2.90 Hz** | 68 帧 / **1.16 Hz** | `:65-69` |
| A2（关点云，60 s） | 1536P @ fps=5 | 173 帧 / **2.93 Hz** | 99 帧 / **1.72 Hz** | `:100-103` |
| A4（降分辨率，40 s） | **720P @ fps=5** | 40 帧 / **1.12 Hz** | 47 帧 / **1.35 Hz** | `:120-123` |
| 复核节拍一致性 | 1536P | 采集节拍 2.99 Hz = 接收节拍 2.99 Hz | 1.52 / 1.52 Hz | `:40-48` |
| 到达延迟 p50/max | 1536P | 31.4 / 42.7 ms | 21.9 / 36.1 ms | `:44` |
| 配对 >60 ms 的深度帧 | 1536P | — | 12 / 68 帧（17.6%） | `:78` |
| 环境 | 32 核，load 9.81/8.58/8.23，最大 CPU 消费者 = agent 自身 90.3% | — | — | `:86-92` |

该文档已自证的三条证伪（也全部是**文档记录**级）：
点云发布非主因（`:105-107`）、压缩插件无数据（`:110-114`）、分辨率非主因（`:123`）。
首嫌「USB 自动挂起」在 `:131-149` 明确标为**未验证（需 root）**，`A5` 在 `:192` 标 `BLOCKED`。

### 2.3 两套数据的关系：**未解释的冲突，不得当成已解决**

| 配置项 | R7-A4 | R8 |
| --- | --- | --- |
| `color_resolution` | 720P | 720P |
| **`fps`** | **5（launch 默认，A4 未改）** | **15** |
| `point_cloud` | 未记录（A2 已关，A4 是否关未写） | false |
| 结果 RGB | 1.12 Hz | 15.09 Hz |

- 「720P 更慢」的结论（`w1_c1_camera_throughput.md:123`）建立在 **`fps=5` 的对照组**上；
  R8 在同样的 720P 下用 `fps=15` 拿到了 15.09 Hz，**这是 `fps` 参数未受控的实验**。
- 因此 **`H4（USB 自动挂起）既未被证实也未被证伪**：R8 的数据说明"这条链能跑满 15 fps"，
  但 R8 从未检查 `power/control`（`kinect_up.sh` 全文无该项检测），也没有记录当时的 host 负载。
- 结论只能是：**R7 的 1–3 Hz 不能作为"Azure Kinect 就跑不到 5 Hz"的证据，R8 的 15 Hz 也不能作为"H4 已排除"的证据。**

**需要补的证据**：在同一台机器上做 2×2 受控实验（`fps∈{5,15}` × `power/control∈{auto,on}`），
每组 60 s，同时落 `frames.jsonl` 与 `/sys/bus/usb/devices/*/power/control` 快照。缺这份数据前，
新工程**不得**在文档里写任何关于相机可达帧率的结论。

---

## 3. RGB-D 对齐方式与时间同步策略

### 3.1 对齐：**SDK/驱动侧几何对齐（不是视觉节点里的软件配准）**

| 环节 | 实现 | 证据 |
| --- | --- | --- |
| 对齐算法 | `k4a_transformation_.depth_image_to_color_camera()` —— k4a SDK 用**出厂标定的内参+外参**把深度图重投影到彩色相机像平面 | `drivers/azure_kinect_ros_driver/src/k4a_ros_device.cpp:412-428`（`if (rectified) { ... depth_image_to_color_camera(...) }`） |
| 输出话题 | `/depth_to_rgb/image_raw` | `k4a_ros_device.cpp:1004-1023`（`count_subscribers("depth_to_rgb/image_raw")`） |
| 输出帧名 | `rgb_camera_link`（正确：对齐后深度已在彩色像平面） | `k4a_ros_device.cpp:1021` |
| 像素尺寸 | 对齐后 = 彩色分辨率（720P → 1280×720） | R8 `manifest.json: camera.depth_size=[1280,720]` |
| 内参 | `/depth_to_rgb/camera_info` 用**彩色**内参 | `k4a_ros_device.cpp:868`：`calibration_data_.getRgbCameraInfo(depth_rect_camera_info)`（变量名与来源反着写，**功能正确但极易误读**） |
| 反向对齐 | `color_image_to_depth_camera()` → `/rgb_to_depth/image_raw`，帧名 `depth_camera_link` | `k4a_ros_device.cpp:535-536`、`:1124` |

> 结论：**是"驱动侧、基于 SDK 出厂标定的几何对齐"，不是"视觉节点里的点云/深度软件配准"。**
> 反投影只需要该路的内参 + 深度图，不需要再做一次配准（R7 的 `depth_to_points` 就是这样做的，
> 见 `meic_vision_core` 的 `preprocess.cpp`）。

### 3.2 时间同步：**两套不同的策略，都不是 ROS 的 exact/approximate time synchronizer**

| 侧 | 策略 | 容差 | 证据 |
| --- | --- | --- | --- |
| **R7 感知节点** | 深度帧按 `header.stamp` 建历史（`head_depth_history_`），按请求的图像 stamp **就近挑**，超容差判 `RGB_DEPTH_TIME_MISMATCH` | `SYNC_TOLERANCE_S = 0.060`（60 ms） | 常量 `meic_vision_detector/include/meic_vision_detector/node.hpp:145`；取帧逻辑 `node.cpp:3069-3088`；另一处 `RgbdPairingQueue sync_pairing_{32, SYNC_TOLERANCE_S, 0.8, 0.15}` 在 `node.hpp:423` |
| **R8 采集** | 每个采集节拍到来后取「第一个 stamp 不早于节拍的 RGB」，再在深度环形缓冲里取 `|Δt|` 最小的一帧；超容差**跳过并计入 skipped**，不硬凑 | `--max-sync-dt` 默认 **50 ms**（`manifest.json: timing.max_sync_dt_ms = 50.0`） | 文档化在 `r8/capture/capture_rgbd.py:19-24`；缓冲在 `:956-957`（`depth_buf`/`rgb_buf` deque）；配对在 `:1054-1070` |
| **旧导航（pb2025）** | `message_filters::sync_policies::ApproximateTime<Odometry, Path>` —— 因为 Humble 的 `Twist` 无 stamp，拿 `local_plan` 的 stamp 冒充 `cmd_vel` 的时间戳 | `SyncPolicy(100)` 队列 | `nuwa_robotics/third_party/pb2025_ws/src/pb2025_sentry_nav/fake_vel_transform/src/fake_vel_transform.cpp:67-73`、`README.md:7-8` |

### 3.3 消息内 stamp 的来源

- **驱动**：`capture.get_depth_image().get_device_timestamp()` / `get_color_image().get_device_timestamp()` →
  `timestampToROS(...)`，即**设备时间戳**，不是订阅端的接收时刻。
  证据：`k4a_ros_device.cpp:1019`（depth_rect）、`:1111` 附近（color）；`CameraInfo` 的 stamp 也复用同一个 `capture_time`（`:1014,1025`）。
- **R7 节点**：三分离——`observed_at_s`（传感器 stamp）/ `received_at_s`（回调）/ `processed_at_s`（算完），
  由 `common::make_observation_time(...)` 构造（`node.cpp:2213`）；`node.hpp` 的 `SYNC_TOLERANCE_S` 比较的是 `observed`。
- **R8**：`frames.jsonl` 同时存 `rgb_stamp`/`depth_stamp`（设备 stamp）与 `wall_time`（落盘墙钟）与
  `frame_age_ms = wall − stamp`，三者在同一行，可直接校验时钟同源。这是**新工程应照抄的落盘格式**。

---

## 4. 驱动自检清单（命令级，明确区分已实测 / 未实测）

> 判据一律给出**数值阈值**。`本轮执行` 列表示本轮审计是否**真的跑过**这条命令——
> 全部为「否」，因为本审计是只读且未启动相机（见 §0）。`历史证据` 列说明仓库里是否已有该条的实测结果。

### 4.1 启动前（不碰相机，10 秒）

| # | 检查项 | 命令 | 通过判据 | 本轮执行 | 历史证据 |
| --- | --- | --- | --- | --- | --- |
| P1 | ROS 版本 | `grep -c . /opt/ros/humble/setup.bash` | 文件存在（R7 硬要求 Humble） | 否 | `start_vision.sh:170,284` |
| P2 | 设备在 USB 上 | `lsusb \| grep -E '045e:097[cd]'` | **恰好 2 行**（097c 深度 + 097d 彩色），0 行=没插好，>2 行=多个 Kinect | 否 | `start_vision.sh:174,291`；`kinect_up.sh:65` |
| P3 | USB 链路速率 | `lsusb -t \| grep -A1 5000M` | 两路都显示 **5000M**；出现 480M 即插了 USB2 | 否 | `w1_c1_camera_throughput.md:91` 记录为 5000M |
| P4 | **USB 自动挂起** | `for d in /sys/bus/usb/devices/*/; do v=$(cat $d/idVendor 2>/dev/null); [ "$v" = 045e ] && echo "$d $(cat $d/idProduct) $(cat $d/power/control)"; done` | 两行都是 **`on`**；出现 `auto` 即未修（R7 首要嫌疑，需 root） | 否 | `start_vision.sh:213-236` 会检测并告警；`w1_c1_camera_throughput.md:133-149` 记录 `2-2.1=auto`（**未修**） |
| P5 | 残留驱动进程 | `ps -eo pid,args --no-headers \| awk '$2 ~ /azure_kinect_ros_driver\/lib\/azure_kinect_ros_driver\/node/'` | **0 行** | 否 | `start_vision.sh:190-200`（连"只匹配 argv[0]"的教训都写进去了） |
| P6 | 驱动 libexec 布局 | `test -e /data/RGBD/azure_kinect_ws/install/azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node` | 存在；缺失时从 `bin/node` 建软链 | 否 | `start_vision.sh:238-243` 就是为此存在的补丁（外置 CMakeLists 装到 `bin`，见 §1.2） |
| P7 | 内参存在 | `ros2 topic echo --once /rgb/camera_info --field k` | `fx>0, fy>0`，且 `width/height` 与当前分辨率一致 | 否 | R7 `reports/field_B/camera_info.json`（`fx=606.35, fy=606.38, 1280×720`）是**同一台相机的历史内参**，可用于比对但不能当现值 |
| P8 | 内核/udev 权限 | `ls -l /dev/bus/usb/002/*`（配合 §1.1 的 Dev 号） | 当前用户可读写；否则要 udev 规则 | 否 | 无（`w1_c1_camera_throughput.md:170-174` 记录 `usbreset` 需 root 失败） |

### 4.2 启动后（每条都要**留原始数据**）

| # | 检查项 | 命令 / 做法 | 通过判据 | 本轮执行 | 历史证据 |
| --- | --- | --- | --- | --- | --- |
| R1 | 两路出图且编码正确 | `ros2 topic echo --once /rgb/image_raw --field encoding`、`... /depth_to_rgb/image_raw --field encoding` | `bgra8`（或 `rgb8`）/`16UC1`；深度必须是 **`16UC1`（mm）或 `32FC1`（m）**，其它即单位不明 | 否 | `start_vision.sh:382-387`（`--diag` 打印这两项） |
| R2 | **驱动交付率**（不是落盘率） | 60 s 内统计**回调次数**，同时打印 `header.stamp` 与单调钟两套节拍 | 720P@15fps：RGB 与 Depth **各自 ≥ 14.0 Hz**；且两套节拍差 **< 1%**（否则订阅端有问题） | 否 | **R8 原始数据：15.087 / 15.063 Hz（PASS）**；R7 文档：2.90 / 1.16 Hz（FAIL，但有 fps 未受控的疑点） |
| R3 | 帧间隔尾部 | 同一份数据里算 p50/p95/max | `p50` 与 `1/fps` 相差 **< 5%**，且 `p95 < 3×p50`、`max < 5×p50` | 否 | R8 落盘帧 p95=800 ms / max=6336 ms 在 `target_hz=5` 下算正常；**驱动层的 p95 无人算过** |
| R4 | RGB↔Depth 配对残差 | 逐帧 `|rgb_stamp − depth_stamp|` | p95 **< 5 ms**、max **< 20 ms**（对齐深度应几乎同刻）；> 60 ms 的帧比例必须记录 | 否 | **R8 原始数据：p50 0.056 / p95 0.078 / max 0.089 ms（远超判据 PASS）**；R7 文档：p50 0.3 ms 但 p95 200 ms、12/68 帧 >60 ms（FAIL） |
| R5 | 到达延迟（age） | `wall_time − header.stamp` | p95 **< 100 ms**、max **< 200 ms** | 否 | **R8 原始数据：p95 63.1 / max 112.3 ms（PASS）**；R7 文档：p50 144.5 ms（FAIL） |
| R6 | 时钟同源 | 记录首末 stamp 与首末墙钟 | 漂移 **< 50 ms / 60 s** | 否 | R7 文档 `:45`：+0.8 ms(RGB) / +7.4 ms(Depth)，60 s 内（PASS，文档级） |
| R7C | 双实例检测 | `ros2 node list \| grep -c azure` | **1** | 否 | `kinect_up.sh:71-103` |
| R8C | CPU 占用 | `top -b -n1 -p $(pgrep -f azure_kinect_ros_driver/lib)` | 单实例驱动 **< 50%** 单核；点云关闭时 R7 曾见 23% | 否 | `w1_c1_camera_throughput.md:112`（23%，点云关） |

### 4.3 新工程必须先做、且现在**完全没有**证据的两件事

| # | 事项 | 为什么必须先做 | 缺什么 | 怎么补 |
| --- | --- | --- | --- | --- |
| N1 | **受控帧率实验**（`fps∈{5,15}` × `power/control∈{auto,on}`） | 现有两套数据互相矛盾（§2.3），任何一个数字都不能写进验收表 | 4 组 × 60 s 的 `frames.jsonl` + `power/control` 快照 + host load | 按 R8 的 `capture_rgbd.py` 落盘格式采，不启动感知节点 |
| N2 | **相机-车体外参标定** | R7 的外参是**硬编码占位**（见 `tf_frame_audit.md` §3），`base_link` 下的所有坐标都不成立 | 一份带 `origin` 可追溯的实测外参文件 | 跑 `ros2 run meic_vision_bringup calib_extrinsics`（工具存在，`docs/calibration.md:10`），产出**必须落文件**并写进 manifest |

---

## 5. 结论

1. **驱动链本身清楚且可复现**：外置 `/data/RGBD/azure_kinect_ws` + `azure_kinect_ros_driver@6ffb95a5` + k4a SDK 1.4.x，
   启动命令、必需参数、三个已知坑（双 false 点云、单实例、SIGINT 收尾）全部有文件级证据。
   R7 仓内 `drivers/` 是镜像，**新工程不要复制它**，只登记依赖的外部工作空间路径与版本。
2. **帧率问题尚未定论**。R8 有逐帧原始数据证明「720P@15fps 下驱动交付 15.09/15.06 Hz、配对残差 <0.1 ms」，
   R7 只有文档记录证明「1536P 或 720P@5fps 下只有 1–3 Hz」。两者 `fps` 参数不同，实验未受控。
   新工程在任何文档里写相机帧率之前，必须先补 §4.3 的 N1。
3. **RGB-D 对齐是驱动/SDK 侧几何对齐**（`k4a_transformation.depth_image_to_color_camera`），
   消费方只需该路内参即可反投影，**不需要也不应该**再做一次软件配准。
   但注意 `/depth_to_rgb/camera_info` 的构造代码里变量名与来源反着写（`k4a_ros_device.cpp:867-868`），是误读高发点。
4. **时间同步是"就近配对 + 硬容差拒绝"，从未使用 ROS exact/approximate synchronizer**；
   60 ms（R7）与 50 ms（R8）两个容差并存，新工程必须**只保留一个**并写进 `docs/acceptance/`。
