# nvwa_br_detector（C++ / ament_cmake）

> BR 的**感知节点**：订阅 RGB / 深度 / 内参 / 里程计，调用 `nvwa_br_perception_core`，发布四类事实。
> 只做收发 —— 不决策、不发动作、不碰串口、没有任务状态机。
>
> 语言：**C++17 · ament_cmake**（原 Python 实现已随本次移植删除）。

---

## 1. 包定位

| 层级 | 说明 |
|---|---|
| 感知层（适配） | 把 ROS 世界翻译成算法输入，把算法结果翻译成 ROS 消息 |
| 上游 | `nvwa_facts`、`nvwa_br_perception_core`、`nvwa_interfaces` |
| 下游 | 行为树（`nuwa_mission_decision` / `nvwa_br_mission_runner`） |

## 2. 职责边界

| 本包做 | 本包不做 |
|---|---|
| 订阅图像/深度/内参/里程计，做**时间同步与帧名断言** | 决定"去抓哪一件" |
| 跑 `O_transfer` 等算子，维护世界状态表 | 发送速度/关节/夹爪指令 |
| 发布 `BlockArray` / `TowerArray` / `SlotRecordArray` / `VisionEventArray` | 与下位机串口通信 |
| 提供 `RequestScan` 服务与 JSON 调试旁路 | 持有 `S_*` 状态机 |
| 提供 `meic_vision_debug` 观察窗口 | 让调试代码影响判据（窗口是独立进程） |

## 3. 目录结构

```
nvwa_br_detector/
├── CMakeLists.txt / package.xml     # ament_cmake；库 + 两个可执行文件 + gtest
├── include/nvwa_br_detector/
│   ├── node.hpp           # 节点：订阅/同步/帧断言/TF/七种 kind 分派/发布
│   ├── convert.hpp        # 事实 -> 消息字段的映射（**纯函数**，枚举编码表在这里）
│   ├── request_guard.hpp  # 请求准入：JSON 解析 + 类型/白名单/有限数值/限流（**纯函数**）
│   └── debug_view.hpp     # 四联画面调试窗口（渲染是**纯函数**）
├── src/{node,convert,request_guard,debug_view,main}.cpp
├── config/detector_params.yaml      # 本包自有部署参数（阈值仍在 bringup 的 vision.yaml）
├── launch/{detector,debug}.launch.py # launch 本身是 Python，起动的是 C++ 可执行文件
├── test/test_detector.cpp           # 53 个 gtest
└── README.md                        # 本文件
```

三层拆分的理由（与 Python 版一致，但边界更硬）：

* **`convert.hpp`**：枚举编码是对外协议（`MIXED` 不能退化成 `UNKNOWN`），纯函数才能进 CI，
  且**不依赖 ROS**；
* **`request_guard.hpp`**：准入规则被两个入口共用。服务入口把类型化字段**包成与 JSON 完全
  相同的 `JsonValue`**，因此"两个入口走同一套校验"在类型上不可绕过；
* **`node.hpp`**：ROS 类型只在这一层出现。所有回调都过 `guard()` 异常闸门；
* **`main.cpp`**：两个可执行文件共享同一份启动骨架（用 `-DMEIC_VISION_ENTRY_*` 选入口），
  避免两份 main 慢慢漂移。

## 4. 输入

| 话题 | 类型 | 说明 |
|---|---|---|
| `/nuwa/camera_head/rgb` | `sensor_msgs/Image` | 头部彩色图，**时间戳必须来自 `header.stamp`** |
| `/nuwa/camera_head/depth` | `sensor_msgs/Image` | **主路径**：对齐到彩色的深度图（`16UC1` mm / `32FC1` m 自动换算） |
| `/nuwa/camera_head/camera_info` | `sensor_msgs/CameraInfo` | **必需**：运行时覆盖内参，分辨率变化告警 |
| `/nuwa/camera_head/points` | `sensor_msgs/PointCloud2` | **回退路径**（`use_depth_image:=false` 时才用） |
| `/nuwa/camera_wrist/{rgb,depth,camera_info,points}` | 同上 | 腕部相机（举臂精测：塔顶六面 / 座孔 / 五色石） |
| `/nuwa/br/odometry` | `nav_msgs/Odometry` | **I1 的输入**：静止时长由视觉自己量，不接受上层自报 |
| `/nuwa/vision/request_scan` | `nvwa_interfaces/srv/RequestScan` | 扫描请求（服务，推荐） |
| `/nuwa/vision/request` | `std_msgs/String`(JSON) | 同一套准入规则，调试/兼容入口 |

图像类话题用 `SensorDataQoS`（best effort）：相机驱动绝大多数是 best effort，用可靠 QoS 会
一条都收不到，表现成"话题有数据但节点不动"。

### 4.1 为什么默认订阅**深度图**而不是点云

| 输入 | 代价（848×480） | 用途 |
|---|---|---|
| 深度图 + `camera_info`（ROI 反投影） | **0.6 ms** | 主路径 |
| `PointCloud2` + 迭代器 | 数 ms | 回退 |
| `PointCloud2` + 逐点生成器（Python 旧路） | **~417 ms** | 禁用 |

除速度外还有正确性收益：深度图与彩色图是同一次 `align_depth` 的产物，天然同帧、同内参、
同一光学系 ——"点云是哪个坐标系"这一整类事故从根上消失。

## 5. 输出

| 话题 | 类型 | 内容 |
|---|---|---|
| `/nuwa/vision/blocks` | `nvwa_interfaces/BlockArray` | 每件：`slot_id`、`track_id`、品类、颜色、`up_face`、翻转方案、可抓性、位姿、像素框 |
| `/nuwa/vision/towers` | `nvwa_interfaces/TowerArray` | 每塔：状态、总高、顶层宽、垂直度（含 `valid`）、顶面颜色、归属队 |
| `/nuwa/vision/world_state` | `nvwa_interfaces/SlotRecordArray` | 全量槽位 + 置信度 + 观测时刻 + TTL + 来源等级 |
| `/nuwa/vision/events` | `nvwa_interfaces/VisionEventArray` | 边沿触发事件（`TOWER_OK` / `TOP_NEEDS_FLIP` / `PREDICTION_MISMATCH` …） |
| `/nuwa/vision/{blocks,towers,world_state,events}_json` | `std_msgs/String` | **仅 `publish_json:=true`**，给还没迁到消息的消费者/调试用 |

字段语义见 [`docs/ros_interfaces.md`](../../../../docs/ros_interfaces.md)；编码值见
[`nvwa_interfaces`](../../../interfaces/nvwa_interfaces/README.md)。

**枚举编码（对外协议，改这里等于破坏兼容）**

| 字段 | 取值 |
|---|---|
| `kind` | 0 UNKNOWN / 1 HEAVY_350 / 2 TOP_200 |
| `color`、`scoring_team`、`flip.target_color` | 0 UNKNOWN / 1 RED / 2 BLUE |
| `up_face`、`top_face` | 0 UNKNOWN / 1 PURE_RED / 2 PURE_BLUE / **3 MIXED** |
| `source_level` | 0 L0_ROI_3D / 1 L1_2D_DEPTH / 2 L2_SINGLE_3D / 3 L3_PRIOR |
| `tower.state` | 0 UNKNOWN / 1 EMPTY / 2 FOUNDATION_PLACED / 3 STACK_READY / 4 COMPLETE / 5 WRONG_ORDER / **6 OCCUPIED_OR_INVALID** / **7 LEANING** |

> `MIXED=3` 独占一个码位：它是开赛时 12 个塔顶的默认朝向（4.1.4），决策层必须能区分
> "必须翻转"和"看不清"。`LEANING=7 / OCCUPIED_OR_INVALID=6` 与枚举**声明顺序相反**，
> 按声明顺序编码会让行为树把"倾斜超限，继续叠会倒"读成"塔位被占"。两条都有 gtest 守着。

## 6. 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `config_path` | `""` | 留空走级联回退（显式 → `MEIC_VISION_CONFIG` → ament share → 源码树） |
| `team` | `red` | 本队颜色（影响 `TOP_FACE_MISMATCH` 与保护法则统计） |
| `odom_topic` | `/nuwa/br/odometry` | I1 的位姿来源 |
| `map_frame` | `map` | SLOT/HOLE/BALL 的槽位定位源 |
| `head_rgb_topic` / `head_depth_topic` / `head_info_topic` / `head_points_topic` | `/nuwa/camera_head/*` | 头部四路输入 |
| `wrist_rgb_topic` / `wrist_depth_topic` / `wrist_info_topic` / `wrist_points_topic` | `/nuwa/camera_wrist/*` | 腕部四路输入 |
| `use_depth_image` | `true` | **true 走深度图；false 退回 PointCloud2** |
| `publish_json` | `false` | 是否额外发 `*_json` 旁路话题 |
| `scan_idle_hz` / `scan_boost_hz` | `5.0` / `20.0` | 空闲与请求时的扫描频率（**每拍重读**，改参数不必重启） |
| `log_period_s` | `5.0` | 快照日志最小间隔（世界状态变化时另有一次） |

部署参数样例见 `config/detector_params.yaml`。**阈值与槽位不在这里**：它们在
`nvwa_br_bringup/config/vision.yaml`，规则常量在 `nvwa_facts/rules.hpp`（带条号）。

## 7. 可执行文件用法

### 7.1 `meic_vision_node`（感知节点）

```bash
ros2 run nvwa_br_detector meic_vision_node                      # 全部用默认参数
ros2 run nvwa_br_detector meic_vision_node --ros-args -p team:=red
ros2 run nvwa_br_detector meic_vision_node --ros-args \
  -p config_path:=/path/to/vision.yaml -p publish_json:=true -p use_depth_image:=false
ros2 run nvwa_br_detector meic_vision_node --ros-args \
  --params-file $(ros2 pkg prefix nvwa_br_detector)/share/nvwa_br_detector/config/detector_params.yaml
ros2 launch nvwa_br_detector detector.launch.py team:=blue     # 单包联调
ros2 launch nvwa_br_bringup meic_vision.launch.py              # 走 bringup（推荐）
```

启动会播一段**真实自检**的动画（`terminal::startup_checks`），每一项都是检测结果而不是
写死的勾：`规则与配置` / `2D 图像后端` / `深度/彩色输入` / `内参 camera_info` /
`里程计 odom` / `map->base_link TF`。"还没收到数据"显示为等待（黄圈）而不是红叉，
否则冷启动永远四行红叉，现场就会习惯性忽略。

请求一次扫描（两个入口等价）：

```bash
# 服务（推荐）
ros2 service call /nuwa/vision/request_scan nvwa_interfaces/srv/RequestScan \
  "{kind: 'TRANSFER', zone: 'transfer_01', timeout_ms: 300.0}"

# JSON 话题（调试/兼容）
ros2 topic pub --once /nuwa/vision/request std_msgs/String \
  "{data: '{\"kind\": \"HOLE\", \"zone\": \"central_base\", \"timeout_ms\": 500}'}"
```

七种 `kind` 与它们真正调到的算子：

| kind | 算子 | 用哪路相机 | 额外依赖 |
|---|---|---|---|
| `TRANSFER` / `BOX` | `O_transfer`（内部派发 `O_box` / `O_top`） | 头部 | — |
| `SLOT` | `O_slot` | 头部（看侧面轮廓） | `map -> base_link` TF |
| `TOP` | `O_top`（六面 + 翻转方案） | **腕部（须斜视）** | 该件已有 TRANSFER 事实 |
| `HOLE` | `O_hole` | **腕部（须近垂直俯视）** | `map -> base_link` TF |
| `BALL` | `O_ball`（是否落座） | **腕部** | `map -> base_link` TF |
| `TAG` | `O_tag`（只给"走近"与自检用） | 头部 | OpenCV `aruco` + `head->base` TF |

### 7.2 `meic_vision_debug`（调试窗口，独立观察者）

```
用法：meic_vision_debug [选项]
  --synthetic            用合成场景渲染，不需要相机与 ROS
  --save <路径>          把当前画面存成图片（png/jpg）后退出
  --rgb-topic <话题>     彩色图话题（默认 /nuwa/camera_head/rgb）
  --depth-topic <话题>   深度图话题（默认 /nuwa/camera_head/depth）
  --rate <Hz>           订阅模式的刷新率（默认 10）
  --window <标题>        窗口标题（默认 MEIC vision debug）
  --team <red|blue>      顶部状态条显示的本队颜色（默认 red）
  -h, --help             显示本帮助
```

```bash
ros2 run nvwa_br_detector meic_vision_debug                       # 订阅话题、开窗口
ros2 run nvwa_br_detector meic_vision_debug --synthetic           # 合成场景，不需要相机
ros2 run nvwa_br_detector meic_vision_debug --synthetic --save /tmp/view.png
ros2 run nvwa_br_detector meic_vision_debug --save /tmp/v.png      # 无显示器/远程：存图后退出
ros2 launch nvwa_br_detector debug.launch.py synthetic:=true
```

四联画面（固定 1280×760 画布）：

```
┌────────────── 顶部：本队 / 2D 后端 / 静止时长 / 刷新率 / 事件数 ──────────────┐
├──────────────────────────┬────────────────────────────────────────────────┤
│ 彩色 + 叠加              │ 深度伪彩（越亮越近）                            │
│  · 件的像素框与标签       │                                                │
├──────────────────────────┼────────────────────────────────────────────────┤
│ 世界状态表（非 UNKNOWN）  │ 塔状态 / 事件                                   │
└──────────────────────────┴────────────────────────────────────────────────┘
```

* 无显示器时**不崩**：检测 `DISPLAY` / `WAYLAND_DISPLAY`，缺失或 `imshow` 抛异常时打印
  "改用 `--save <路径>` 存图"并按原速率继续渲染；
* 中文面板标签用系统 FreeType 光栅化 `NotoSansCJK`（与 Python 版同一字体、同一 face
  index）。字体缺失时自动退化为 ASCII + `cv::putText`：宁可丑，也不能因为缺字体打不开；
* 渲染里所有坐标先裁剪再写像素，贴合用 `paste_into()` 做区域校验 —— 渲染函数**不抛异常**
  （窗口崩掉的那一刻往往正是最需要它的时候）。

## 8. 关键实现要点（逐条对应不变量）

| 不变量 | 处理 |
|---|---|
| **D1** 坐标系只变换一次 | 深度反投影固定产出相机光学系，TF 一次转到 `base_link`；投影裁剪前 `tf::require_frame` 断言帧名；帧名不符**拒绝使用**而不是猜 |
| **D2** 内参不硬编码 | 订阅 `camera_info` 覆盖，分辨率变化告警；深度与彩色分辨率不一致时**硬卡一道**并把修法写进日志 |
| **D3** 三条流同帧 | RGB / 深度 / 点云 `header.stamp` 相差 ≤ 60 ms，超限丢弃本帧 |
| **D4** 静止时长不自报 | 只喂位姿给 `StationarityMonitor`，静止判定由视觉自己量 |
| **D5** 请求有有效期限 | `timeout_ms` 夹到 [20,5000] ms，**一次性消费**（不清空会每帧重复测同一件） |
| **E1** `track_id` 不覆盖 `slot_id` | `Block` 里两个字段都发：一个管身份，一个管位置 |
| TF 断了 | 该次测量 `UNKNOWN`，**绝不用配置默认外参兜底**（唯一例外：`base_link <- 头部相机` 的固定安装外参，且只告警一次；腕部永不回退） |
| 没看到颜色 | **不写 `EMPTY`** ——"没看见"不等于"是空的" |
| 时间基准 | 一律 ROS 时钟 `now()` 与 `header.stamp`；**禁止** `std::chrono::steady_clock` 参与任何判据（纪元不同会让 I2 龄期判据随机通过，比不检查更危险） |
| 异常穿透 | 每个回调都过 `guard()`；`tick()` 里再套一层；顶层 `main` 兜底。一次未捕获异常等于感知永久停摆 |

## 9. 安全与健壮性自查（`docs/port_to_cpp.md` §8）

| §8 要求 | 本包做法 |
|---|---|
| 先校验 `step` / `data.size()` / `channels` 再包 `cv::Mat` | `validate_image_layout()`：宽高为正 → `step >= width*bytes_per_pixel` → `data.size() >= step*(height-1) + width*bytes_per_pixel`，且宽度/高度乘法的溢出都单独判掉。不合法**直接丢帧**，日志写明"哪个字段差多少" |
| 未知 encoding 丢弃并告警（每 5 s 最多一条） | `image_to_bgr` / `depth_to_meters` 各自识别编码；未知即丢弃。告警走 `ThrottledWarn`：按**调用方给的 ROS 时间**限频 5 s，无可变全局状态，也不会"报 3 次后永久静默" |
| 深度图换算前同样校验字段与长度 | `depth_to_meters` 与图像共用同一套校验；`16UC1`→mm×0.001、`32FC1`→原值，**只在这一点换算**。返回值总是新分配（`convertTo`/`copyTo`），不别名消息缓冲区 |
| 点云：字段长度与分辨率不符要显式处理 | 三层校验：`x/y/z` 必须是 `FLOAT32` 且 `offset+4 <= point_step`；`row_step >= width*point_step`；`data.size() >= row_step*(height-1) + width*point_step`。三层都过才允许迭代 |
| 不在回调外保存指向 `message->data` 的裸指针 | `image_to_bgr` 的 bgr8 分支是零拷贝视图，**头文件写明"生命周期只到回调结束"**；`to_image_slot`/`to_depth_slot` 立刻 `cvtColor` + 拷贝进自有 `std::vector`/`cv::Mat`；调试窗口 `copyTo` 后再存成员 |
| 除零 / NaN | 视角计算先判 `length < 1e-9`；深度归一化 `max(hi-lo, 1e-6)`；`depth = max(local.z, 0.10)`；频率 `rate > 0 && isfinite` 才用；深度/点云里的非有限值一律当"无该点"；`verticality_deg` 不可测发 NaN 且带 `verticality_valid=false` |
| 资源泄漏（RAII） | 写图用 `unique_ptr<FILE, fclose>`；其余资源（TF buffer、订阅、服务、定时器）全部智能指针 |
| 缓冲区溢出 / 字符串 | 不用 `sprintf`；数字格式化用 `snprintf(buf, sizeof buf, ...)`，回执等字符串拼接用 `std::string` |
| 未定义行为 / 初始化 | 所有结构体成员带默认初值；解析器的递归深度上限 32（防恶意嵌套导致栈溢出）；渲染前裁剪全部坐标 |
| 竞态 | 单线程执行器；**不使用可变全局状态**（限频告警也是成员而非 static） |
| 失控风险 | 本包**不发布任何指令类话题**（唯一发速度的是 `nvwa_tr_servo`），因此不存在"感知误发动作"的通道 |

## 10. 验收

```bash
cd /data/workspace/nvwa_vision
source /opt/ros/humble/setup.bash
source install/setup.bash                     # 依赖包（common/core/msgs）已构建时

colcon build --packages-select nvwa_br_detector --cmake-args -DBUILD_TESTING=ON
colcon test  --packages-select nvwa_br_detector && colcon test-result --verbose
```

`test/test_detector.cpp`（53 个用例）覆盖：

* **枚举编码表**（含 `MIXED` 独占码位、`LEANING=7` 与枚举顺序相反、`source_level` 兜底到 L3）；
* **时间戳**进位与非法值；
* **请求准入**：kind 白名单/类型、zone 白名单与长度、`NaN`/`Inf`、`[20,5000]` 钳位、
  缺省值、服务入口与 JSON 入口共用同一套规则、滑动窗口限流；
* **JSON 解析失败**（11 种畸形输入 + 嵌套炸弹 + 正常形状）；
* **消息字段自洽校验**（§8）：未知编码、`step` 过小、`data` 截断、`height=0` 下溢、
  带 padding 的合法图、毫米→米换算、点云缺字段/字段越界/`row_step` 过小/数据截断、
  NaN 点被跳过；
* **四联画面渲染**：固定尺寸与通道数、空帧提示、四个面板都有内容、颜色数、无像素框
  不崩、深度全无效/类型不符不崩。

## 11. 依赖

| 类型 | 依赖 |
|---|---|
| 包内 | `nvwa_facts`、`nvwa_br_perception_core`、`nvwa_interfaces` |
| ROS | `rclcpp`、`sensor_msgs`、`nav_msgs`、`geometry_msgs`、`std_msgs`、`tf2`、`tf2_ros` |
| 第三方 | `yaml-cpp`、OpenCV（`core imgproc highgui imgcodecs calib3d objdetect`，**≥4.7**，用 `/usr/local` 的 4.10）、FreeType（中文面板标签） |
| 明确不用 | **`cv_bridge`** —— 它照系统 OpenCV 4.5.4 编译，与本仓库要求的 4.10 同进程会出事。图像消息按 `servo_node.cpp` 的 `to_bgr_mat()` 手工包装 |
