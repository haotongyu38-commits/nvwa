# R7（`nvwa_vision`）源码资产清点

> **摘要**：R7 共 10 个 ROS 2 包（C++17 为主，1 个 Python、1 个纯 msg、1 个 vendor 驱动），
> 1131 个 gtest 用例 + 10 个 `add_test` 目标。事实契约（三值/来源等级/残差置信度）、TTL 世界状态表、
> 事件派生边沿语义、7 个几何算子、`camera_frame` 坐标系契约是**最高价值可迁移资产**；
> 伺服包（直发 `Twist` + 串口）与 `meic_logo_pnp`（YOLO-Pose 9 点）是可参考不可照搬的部分。
> 带绝对路径的配置、硬编码相机内参、`drivers/` 下 vendor 驱动一律不迁移。
>
> **本文件所有路径均相对于 R7 仓库根 `/data/workspace/nvwa_vision`**（除显式写明 `nvwa/...` 的新工程路径）。
> 审计日期：2026-11-23。

---

## 1. 证据头

### 1.1 被审仓库：R7 = `/data/workspace/nvwa_vision`

```bash
$ git rev-parse HEAD
7b176a05ff46d915628787916b7c2a8ff8da147c
$ git log -1 --format='%H %ci %s'
7b176a05ff46d915628787916b7c2a8ff8da147c 2026-11-22 16:23:29 +0800 perf(bench): 扫描节拍不再被请求有效期拖回 idle（1.9 -> 7.2 Hz）
$ git status --short | wc -l
196
$ git rev-parse --abbrev-ref HEAD
integration/w1
```

| 项 | 值 |
|---|---|
| HEAD commit | `7b176a05ff46d915628787916b7c2a8ff8da147c` |
| 提交时间 | `2026-11-22 16:23:29 +0800` |
| 提交标题 | `perf(bench): 扫描节拍不再被请求有效期拖回 idle（1.9 -> 7.2 Hz）` |
| 分支 | `integration/w1` |
| 未提交改动 | **196**（`git status --short` 行数）→ 工作区**不干净**，后文所有「文件:行」均以该 HEAD 的磁盘内容为准，不保证等于任何已提交状态 |

> **重要**：196 条未提交改动意味着 R7 存在大量 WIP。`docs/audit/top_face_flip_audit.md` 自己就写明
> 「`top_orientation.cpp` 是你未提交的改动，按约束未动」。**迁移时不得以"R7 已实现"为由跳过测试**，
> 必须按「文件:行」逐条复核。

### 1.2 写入目标：`/data/workspace/nvwa`

```bash
$ git rev-parse --abbrev-ref HEAD
main
$ git rev-parse HEAD
fatal: 有歧义的参数 'HEAD'：未知的版本或路径不存在于工作区中
$ git log -1
fatal: 您的当前分支 'main' 尚无任何提交
$ git status --short | wc -l
4
```

| 项 | 值 |
|---|---|
| HEAD | **不存在**（分支 `main` 尚无任何提交） |
| 未提交条目 | 4（`?? .gitignore`、`?? AGENTS.md`、`?? cmake/`、`?? nvwa_common/`） |

即新工程目前**没有可引用的 commit 基线**，本文件中的 `nvwa/...` 路径全部是**目标位置建议**，不代表已存在。

### 1.3 未被审计的仓库

`/data/workspace/nvwa_update`（R8）**本次未审计**，因此本文档不含 R8 的任何证据；
`docs/migration/r8_bug_audit.md` 需另起一轮。

---

## 2. 包清单表

统计口径（下文所有数字均按此口径，可复现）：

| 列 | 口径命令 |
|---|---|
| 测试目标数 | `grep -cE "ament_add_gtest\(" <pkg>/CMakeLists.txt`；`add_test(NAME ...)` 单独计 |
| 测试用例数 | `grep -cE '^[[:space:]]*TEST(_F\|_P)?\(' <pkg>/test/*.cpp`（每 `TEST` 宏 = 1 个 gtest 用例） |
| C++ 行数 | `find <pkg> -name '*.cpp' -o -name '*.hpp' \| xargs wc -l` 的 total |

| 包名 | 路径 | 语言 | 依赖 | 职责一句话 | 测试目标数 | 测试用例数 |
|---|---|---|---|---|---|---|
| `meic_vision_common` | `src/common/meic_vision_common` | C++17，**零 ROS 依赖**（仅 `yaml-cpp`） | `yaml-cpp` | 事实契约层：三值真相、来源等级、残差置信度、`camera_frame` 外参契约、`rules` 规则常量、TTL 世界状态表、终端面板 | 9 | **139** |
| `meic_vision_msgs` | `src/custom/interfaces/meic_vision_msgs` | ROS 2 msg/srv（28 `.msg` + 1 `.srv`） | `builtin_interfaces`/`std_msgs`/`geometry_msgs` | 消息契约：`Block`/`Tower`/`SlotRecordArray`/`VisionEventArray`/`VisionDiagnostic`/`LogoOffset`/`ServoVelocity`/`RelativeTargetPose`/`RequestScan.srv` 等 | 0 | 0（无测试） |
| `meic_vision_core` | `src/custom/perception/meic_vision_core` | C++17，**零 ROS 依赖** | `meic_vision_common`、OpenCV（exec） | 纯算法：7 个几何算子、几何分割/证据、`PieceTracker`、`EventDeriver`、`VisionPipeline` 编排、视角预算、RGBD 配对队列 | 15 | **304** |
| `meic_vision_detector` | `src/custom/perception/meic_vision_detector` | C++17 + ROS 2（另有 2 个 `.py`） | `core`/`msgs`/`common`、`rclcpp`、`tf2_ros`、`cv_bridge`、`freetype` | ROS 适配层：订阅/请求/经 TF 转 base_link/发布事实 + 调试窗口（独立进程 `meic_vision_debug`）+ 回放 | 5 | **138** |
| `meic_vision_devtools` | `src/custom/perception/meic_vision_devtools` | C++17，**零 ROS 依赖** | `common`/`core`、OpenCV | 离线工具：合成场景 demo、逐阶段耗时门禁、消费者视角 JSON 导出、CLI 自检 | 1 | **6** |
| `meic_vision_stone` | `src/custom/perception/meic_vision_stone` | Python 3（4 个脚本） | `rclpy`、`python3-opencv`、`python3-numpy` | 五色石（排球）检测提案 + 台架预览，只读光学系、不产抓取事实 | 0 | 0（仅 `tools/test_stone_ros.py` 等台架脚本，非 ROS 测试） |
| `meic_logo_pnp` | `src/custom/perception/meic_logo_pnp` | C++17 + Python 标定脚本 | `rclcpp`、`libopencv-dev`、`yaml-cpp` | 9 点 logo Pose 模型 → 平面 PnP 测距（**与 servo 的 YOLO-bbox 像素链路并存，两套 PnP**） | 0 gtest + **10** `add_test` | **不可数**（裸 `main()` + `REQUIRE` 宏，`test_pipeline.cpp` 34 条、`test_near_field.cpp` 1 条；其余 3 个 `.cpp` 为 0） |
| `meic_vision_servo` | `src/custom/control/meic_vision_servo` | C++17 + ROS 2（另有 1 个 `.py`） | `msgs`/`common`、`rclcpp`、`tf2_ros`、`cv::dnn`/TensorRT/ONNX | TR logo 视觉伺服：YOLO11 bbox → 四角点中心 → 像素差 → PID → `Twist`/`ServoVelocity`/串口帧 | 18 | **164** |
| `nuwa_mission_runner` | `src/custom/mission/nuwa_mission_runner` | C++17 + ROS 2 | `common`/`msgs`、`rclcpp`、`rclcpp_action` | 任务层：事实→三值→黑板→行为树→Action，含规则守卫与放置门控 | 15 | **327** |
| `meic_vision_bringup` | `src/action/bringup/meic_vision_bringup` | C++17 + Python launch/脚本 | `common`/`msgs`、`rclcpp`、`tf2_ros`、`opencv`、`yaml-cpp` | 一键起栈 + 标定三件套（`calib_intrinsics`/`calib_extrinsics`/`calib_color`）+ 数据采集 + Fast DDS SHM 配置 | 4 | **53** |
| （vendor，非自研）`azure_kinect_ros_driver` | `drivers/azure_kinect_ros_driver` | C++ | `K4A`、`rclcpp`、`cv_bridge` | 第三方 Azure Kinect 驱动，**不迁移**（见 §4） | 0 | 0 |

**合计**：自研 10 包，gtest 目标 67，`add_test` 10，gtest 用例 **1131**
（`grep -rhoE '^[[:space:]]*(TEST|TEST_F|TEST_P)\(' src/ --include=*.cpp | wc -l` = 1131）。

> 口径警告：`meic_logo_pnp` 的 10 个 `add_test` 全部是自写 `main()`，失败时只抛
> `std::runtime_error("failed line N")`（`src/custom/perception/meic_logo_pnp/test/test_pipeline.cpp:7-13`），
> **没有 per-case 结果**，因此"用例数"无法与 gtest 口径对齐。迁移到新工程的 gtest 时必须重写。

---

## 3. 可迁移资产清单

标注含义：`直接复用`＝逻辑与接口可照搬（改 include 路径即可）；`移植重写`＝算法正确但接口/依赖不满足新分层，需重写外壳；`仅作参考`＝只借结论或思路，代码不搬。

### 3.1 事实契约（最高优先级）

| 资产 | R7 位置 | 迁移标注 | 理由 / 新工程落点 |
|---|---|---|---|
| 三值真相 + `to_bool` 删除声明 | `src/common/meic_vision_common/include/meic_vision_common/contracts.hpp:23-31` | **直接复用** | `enum class TruthValue{TRUE,FALSE,UNKNOWN}` + `bool to_bool(TruthValue) = delete;` 正是 `AGENTS.md §3.1` 要求；落 `nvwa_common/nvwa_facts` |
| 来源等级四级 | `contracts.hpp:33-39` | **直接复用** | `L0_ROI_3D=0 … L3_PRIOR=3`；`allows_precise_placement()`/`allows_grasp()` 同文件 |
| 残差导出置信度 | `contracts.hpp:68-85`、实现 `src/common/meic_vision_common/src/contracts.cpp:110-120` | **直接复用** | `FitQuality::from_residual` → `conf = exp(-(r/r0)^2)`，ratio = max(0,residual)/max(residual_limit,1e-9)；**这是全仓唯一合法的置信度来源** |
| 视角门槛 `ViewRequirement::observable` | `contracts.hpp:53-67` | 移植重写 | 逻辑可用，但字段名与新工程 `nvwa_calibration/validation` 的口径要统一 |
| 观测时间三分离 | `src/common/meic_vision_common/include/meic_vision_common/observation_time.hpp:1-70` | **直接复用** | `observed_at_s`/`received_at_s`/`processed_at_s` + `coherent(max_latency_s, negative_tolerance_s=0.05)`；`kObservationFutureToleranceS=0.5` 为全局单值 |
| 相机坐标系契约 | `src/common/meic_vision_common/include/meic_vision_common/camera_frame.hpp:1-115` | **直接复用** | 六自由度齐全才 `usable()`；不可用返回**全 NaN**；`pose_frame_id()` 让数值与 `frame_id` 同源；`heading_about_z()` 对退化情形返回 `ill_defined=true` |
| TF 只有两条合法用途 | `src/common/meic_vision_common/include/meic_vision_common/tf.hpp:5-12` | 直接复用 | 「本包不拥有 `base_link` 整棵树；只做 base←相机 与 腕部动态链」 |
| 事实龄期策略 `FactPolicy` | `src/custom/mission/nuwa_mission_runner/include/nuwa_mission_runner/fact.hpp:64-100` | 移植重写 | `max_age_s=0.5`/`min_confidence=0.5`/`max_usable_level=L2_SINGLE_3D`/`expected_frame_id="base_link"`/`max_stream_gap_s=1.0` 的结构可用，但落点应上移到 `nvwa_facts` 而不是任务包 |
| `stamp_is_newer`（旧不覆盖新） | `fact.hpp:60`（声明）+ 同包 `src/` 实现 | 直接复用 | R3「乱序到达是常态」 |

### 3.2 TTL 世界状态表

| 资产 | R7 位置 | 迁移标注 | 理由 |
|---|---|---|---|
| `WorldStateTable` | `src/common/meic_vision_common/include/meic_vision_common/world_state.hpp:1-74` + `src/common/meic_vision_common/src/world_state.cpp` | **直接复用** | 启动即预注册全部槽位为 `UNKNOWN`（`register_slots`）→「表里没有这个槽」这种歧义在结构上不存在 |
| TTL 过期语义 | `world_state.cpp:41`、`world_state.cpp:102`、`src/common/meic_vision_common/src/types.cpp:514` | **直接复用** | 过期时**同时** `state=UNKNOWN` + `confidence=0` + `source_level=L3_PRIOR`，并保留原始 `stamp_s`——正是 `AGENTS.md §3.5` |
| `SlotRecord` 六元组 | `src/common/meic_vision_common/include/meic_vision_common/types.hpp:450-467` | 直接复用 | `state/confidence/stamp_s/source_level/ttl_s/detail` + `age_s()`/`freshness()`/`expired()`/`at()` |
| 单测 | `src/common/meic_vision_common/test/test_world_state.cpp`（11 例） | 直接复用（等价测试） | 迁移必须先让这 11 例在新工程通过 |

### 3.3 事件派生

| 资产 | R7 位置 | 迁移标注 | 理由 |
|---|---|---|---|
| `EventDeriver` | `src/custom/perception/meic_vision_core/include/meic_vision_core/events.hpp:1-100` + `src/custom/perception/meic_vision_core/src/events.cpp` | **移植重写**（语义直接复用） | 三条规则必须在：**边沿触发**、**去抖**（`low_confidence_repeat_s`，`events.cpp:259,288`）、**只报事实**（事件码禁含 PICK/PLACE/MOVE，由 `test_events.cpp:200 EventVocabulary.NoIntentWords` 守） |
| 事件码表与语义注释 | `events.hpp:14-23` | 直接复用 | `TOP_NEEDS_FLIP` 是开赛默认状态不是异常；`NO_TOP_AVAILABLE` 只看传递区且要求该区已完整观测 |
| 单测 | `src/custom/perception/meic_vision_core/test/test_events.cpp`（9 例，含 2 个边沿用例） | 直接复用（等价测试） | `EdgeTrigger.TowerOkEmittedOnce`、`EventDeriver.StoneSeatedOnlyOnEdge` 必须在新工程复现 |
| 动作后验证不回退缓存 | `src/custom/perception/meic_vision_core/src/pipeline.cpp:818-870` | 直接复用 | `verify_prediction` 只在「有显式观测 且 观测晚于动作完成时刻」时才比对，否则 `POST_OBSERVATION_MISSING`/`_STALE` → `UNKNOWN` |

### 3.4 几何算子（7 个）

| 算子 | R7 位置 | 迁移标注 | 职责（引自 R7 头注释） |
|---|---|---|---|
| `O_box` | `src/custom/perception/meic_vision_core/include/meic_vision_core/operators.hpp:17,166-190` + `src/custom/perception/meic_vision_core/src/operators.cpp` | 移植重写 | 350³ 立方顶面：位置/偏航/尺寸/压几层 |
| `O_top` | `operators.hpp:18,190-217` | 移植重写 | 200³ 六面分类 + 翻转方案（`plan_flip`） |
| `O_slot` | `operators.hpp:19,219-247` | 移植重写 | 350/350/200 三层栈：建到第几层/层序/垂直度 |
| `O_hole` | `operators.hpp:20,250-267` | 移植重写 | Ø180 中央基座座孔 |
| `O_ball` | `operators.hpp:21,269-285` | 移植重写 | R100（V3 后 0.210 m）五色石球拟合 |
| `O_tag` / `LogoOperator` | `operators.hpp:23,287-300` | 仅作参考 | logo 校验；新工程对应 `nvwa_br/nvwa_br_perception/meic_logo` |
| `O_transfer` | `src/custom/perception/meic_vision_core/src/transfer.cpp` | 移植重写 | 传递区 350/200 分流（走 `O_box` 或 `O_top`），`transfer.cpp:272` 对置信度设 0.5 上限 |

配套必须一起迁移的算子基础设施：

| 资产 | R7 位置 | 标注 |
|---|---|---|
| 几何分割（同色前景/背景按深度断开） | `src/custom/perception/meic_vision_core/include/meic_vision_core/geometry_segmentation.hpp` + `src/custom/perception/meic_vision_core/src/geometry_segmentation.cpp`（14 例） | 移植重写；`geometry_segmentation.cpp:247-249` 的点数上限必须一起改（见 `r7_bug_audit.md` NVWA-AUDIT-013） |
| 几何证据（平面/RANSAC/正交对/实测边） | `src/custom/perception/meic_vision_core/include/meic_vision_core/geometry_evidence.hpp` + `src/custom/perception/meic_vision_core/src/geometry_evidence.cpp`（9 例） | 移植重写；置信度公式有问题，见 NVWA-AUDIT-006 |
| 立方体可见棱线/角点（单面**不补**8 角点） | `src/custom/perception/meic_vision_core/include/meic_vision_core/cuboid.hpp:108` + `src/custom/perception/meic_vision_core/src/cuboid.cpp:1306-1316`（19 例） | **直接复用语义**：`SINGLE_FACE_ONLY` 时**禁止**画 12 条 OBB 边 = 伪造位姿 |
| 顶面/顶朝向 | `top_face.hpp`、`top_orientation.hpp` + 两个对应 `src/*.cpp` | 移植重写 |
| 层间对齐/塔归属 | `layer_alignment.hpp`、`tower_affiliation.hpp` + `src/*.cpp` | 移植重写 |
| 视角预算 | `view.hpp` + `src/view.cpp`（19 例 `test_view_budget.cpp`） | 直接复用 |
| 几何基础类型/运算 | `src/common/meic_vision_common/include/meic_vision_common/geometry.hpp`、`src/common/meic_vision_common/src/geometry.cpp`（16 例） | **直接复用** → `nvwa_common/nvwa_geometry` |

### 3.5 追踪（时序稳定）

| 资产 | R7 位置 | 标注 | 要点 |
|---|---|---|---|
| `PieceTracker`（EMA + 多帧确认 + 身份保持） | `src/custom/perception/meic_vision_core/include/meic_vision_core/tracking.hpp:1-80` + `src/custom/perception/meic_vision_core/src/tracking.cpp`（23 例） | **移植重写，语义必须等价** | 不做外推；偏航用 sin/cos 加权；融合时刻 = EMA 有效观测时刻（`tracking.cpp:123-139`），**不得用 `min(prev,cur)`** |
| 断链不融合 | `tracking.cpp`（`blend_gap_threshold`）+ `config.tracking.blend_max_gap_s` | 直接复用语义 | 断链按新目标处理，不掺旧数据 |
| 回归用例 | `src/custom/perception/meic_vision_core/test/test_tracking.cpp:349-374`（`ContinuousTrackingDoesNotFreezeTheStamp`）、`:377+`（`LongGapResetsInsteadOfBlendingStaleData`） | **必须整条迁移** | 见 `r7_bug_audit.md` NVWA-AUDIT-010 |
| BoT-SORT 后端 | `botsort.hpp` + `src/botsort.cpp` | 仅作参考 | 依赖推理后端，新工程 `nvwa_common/nvwa_tracking` 是否引入需另定 |

### 3.6 ROS 适配层

| 资产 | R7 位置 | 标注 | 要点 |
|---|---|---|---|
| 采集时刻 TF 查询（不退回最新 TF） | `src/custom/perception/meic_vision_detector/src/node.cpp:3331-3370` | **直接复用** | 带 `stamp_s` 时用 `tf2::timeFromSec(*stamp_s)`；外推失败**显式拒绝**，绝不退化成 `TimePointZero` |
| 帧名断言 | `node.cpp:3091`（`require_frame(depth.frame_id, head_frame_, "深度图")`）、`node.cpp:3014-3018` | 直接复用 | 帧名不符 → 该帧判无效，不猜 |
| 输入实况诊断 | `src/custom/perception/meic_vision_core/include/meic_vision_core/input_rate.hpp` + `src/input_rate.cpp`（17 例，`test_input_rate.cpp`） | **直接复用** | 分别报「相机时间戳帧率」与「实收帧率」、帧龄、同步差、配对成功/失败 |
| RGBD 同帧配对队列 | `rgbd_pairing_queue.hpp` + `src/rgbd_pairing_queue.cpp`，`tolerance_s = 0.060` | 直接复用 | 60 ms 判据的**唯一**实现点 |
| 请求准入（限流 + 白名单 + 一次消费） | `src/custom/perception/meic_vision_detector/src/node.cpp:1440-1500`、`src/request_guard.cpp` | 直接复用 | 回调里**只**做「验证 → 入队 → 打标」，不阻塞（合 `AGENTS.md §7`） |
| 单一权威事实派生 | `src/custom/control/meic_vision_servo/include/meic_vision_servo/logo_pose_fact.hpp` + `src/logo_pose_fact.cpp`（20 例） | 移植重写 | 一个事实三档来源（PnP / 方位降级 / 无效），`source_level` 直连 `allows_precise_placement` |
| 调试窗口独立进程 | `src/custom/perception/meic_vision_detector/src/debug_view.cpp`（62 例 `test_debug_view.cpp`） | 仅作参考 | 「只订阅、只渲染，不写世界状态表」这条边界值得继承 |
| 纯库零 ROS 依赖 | `meic_vision_common`/`meic_vision_core`/`meic_vision_devtools` 三个 `package.xml` 均无 `rclcpp` | **必须继承** | 对应 `AGENTS.md §2` |

### 3.7 logo 视觉伺服

| 资产 | R7 位置 | 标注 | 要点 |
|---|---|---|---|
| 几何：letterbox 映射 + 四角点→中心→像素差/视线角/距离 | `src/custom/control/meic_vision_servo/include/meic_vision_servo/geometry.hpp` + `src/geometry.cpp:112-136`（9 例 `test_geometry.cpp`） | **移植重写** | `yaw_err_rad = atan(dx/fx)` 可用；`range_m = fx*W/w_px` 只有「正对假设」下成立（见 NVWA-AUDIT-007） |
| 单轴 PID（限幅/抗饱和/死区/斜率/丢帧） | `include/meic_vision_servo/pid.hpp` + `src/pid.cpp`（8 例） | 直接复用 | 死区由对齐判据驱动（`servo_node.cpp:185-190`），避免两处阈值打架 |
| 状态机 `ServoState` | `include/meic_vision_servo/servo_state.hpp` + `src/servo_state.cpp` | 直接复用 | `kHorizontalOnly` 是显式部分完成态，不许报 `ALIGNED` |
| YOLO 后处理（xywh+score+NMS，单类） | `include/meic_vision_servo/yolo_postproc.hpp` + `src/yolo_postproc.cpp`（11 例） | 移植重写 | `yolo_postproc.cpp` 的模型输出自检替代固定 8400 |
| ONNX/TensorRT 后端 | `src/logo_detector.cpp`、`src/trt.cpp`、`src/logo_model.cpp`（12 例） | 仅作参考 | 新工程落 `nvwa_common/nvwa_inference` |
| 串口协议 | `docs/serial_protocol.md`、`include/meic_vision_servo/serial_protocol.hpp` + `src/serial_protocol.cpp`（8 例） | 仅作参考 | 速度由视觉直写下位机，**新方案要改成经仲裁器** |
| PnP 位姿（另一条链） | `include/meic_vision_servo/pose_pnp.hpp`、`pose_transform.hpp` + `src/pose_pnp.cpp`（14 例）、`src/pose_transform.cpp`（12 例） | 移植重写 | 3D 位姿应走这条，不该走 bbox 像素 |
| 仲裁器**接口与单测** | `include/meic_vision_servo/velocity_arbiter.hpp` + `src/velocity_arbiter.cpp`（4 例 `test_velocity_arbiter.cpp`） | **移植重写**（仅借 API 形状与优先级序） | 优先级 `ESTOP > REMOTE > ALIGN > NAV`、过期即零速；但 R7 里**没有运行入口**，见 NVWA-AUDIT-001 |

### 3.8 devtools

| 资产 | R7 位置 | 标注 | 要点 |
|---|---|---|---|
| 合成场景 demo（三算子跑通） | `include/meic_vision_devtools/demo.hpp` + `src/demo.cpp` | 移植重写 | 350→`O_box`、200→`O_top`、三层塔→`O_slot` |
| 逐阶段耗时门禁 | `include/meic_vision_devtools/profile.hpp:20-21` + `src/profile.cpp` | 移植重写 | 目标：最坏路径 ≤50 ms、单算子 ≤15 ms（`O_ball` 的 RANSAC 最贵） |
| 消费者视角 JSON 导出 | `include/meic_vision_devtools/scene_json.hpp` + `src/scene_json.cpp` | 直接复用 | 与行为树同学对齐字段名的唯一手段 |
| 自检 CLI | `include/meic_vision_devtools/cli.hpp` + `src/cli.cpp` | 直接复用 | `--budget`/`--rules` 打印规则映射 |
| 单测 | `test/test_devtools.cpp`（6 例） | 直接复用 | 内含「算子名与结论」回归（`test_devtools.cpp:64,173-175`） |

### 3.9 bringup 标定与采集

| 资产 | R7 位置 | 标注 | 要点 |
|---|---|---|---|
| 内参标定 | `src/action/bringup/meic_vision_bringup/src/calib_intrinsics_main.cpp` + `include/meic_vision_bringup/calib_intrinsics.hpp` | 移植重写 | 落 `nvwa_common/nvwa_calibration/camera_intrinsics` |
| 外参标定 | `src/calib_extrinsics_main.cpp` + `include/meic_vision_bringup/calib_extrinsics.hpp` | 移植重写 | 落 `nvwa_common/nvwa_calibration/camera_extrinsics`；**必须能产出 `camera_frame.hpp` 要求的六自由度 + `origin`** |
| 颜色自标定 | `src/calib_color_main.cpp` + `include/meic_vision_bringup/calib_color.hpp` | 直接复用 | 从当前光照采红/蓝参考，替代固定色度门限（`config/vision.yaml:73-81`） |
| 数据集采集（含 TF 落盘） | `src/collect_dataset_main.cpp`（`tf_buffer_` 在 `:203-206`，`lookupTransform` 在 `:279`） | 移植重写 | 采集时就该存下 TF，否则回放必然 `NO_TF`（`docs/audit/camera_only_real_geometry.md` 的现场就是 `/tf=0`） |
| 数据集目录约定 | `include/meic_vision_bringup/dataset_layout.hpp` + `src/dataset_layout.cpp`（16 例） | **直接复用** | 采集/回放/验收三方共用的目录契约 |
| 图像助手 | `include/meic_vision_bringup/image_helpers.hpp` + `src/image_helpers.cpp`（8 例） | 直接复用 | |
| 标定一致性 | `test/test_calibration_parity.cpp`（10 例） | **必须迁移** | 「外参高度写错 30 mm → `O_box`/`O_top` 的俯角 γ 全错，可观测性判定反过来」（`test_calibration.cpp:4`） |
| Fast DDS SHM 配置 | `config/fastdds_shm.xml` + `launch/real_kinect.launch.py`（`dds_shm` 参数默认 `true`） | **移植重写（结论必须继承）** | 见 `docs/audit/dds_frame_delivery.md`：不配 SHM 时 12 s 收 0 条 |
| 现场自检 | `tools/start_vision.sh`、`tools/probe_rate.py`、`tools/measure_camera.py`、`tools/diagnose_input_chain.py`、`tools/measure_ingest_rate.sh`、`tools/run_pipeline_probe.sh` | 移植重写 | 对应新工程 `scripts/check_runtime.sh` |
| 回放/验收工具 | `tools/replay_bag_acceptance.py`、`tools/test_bag_replay_contract.py`、`tools/inspect_real_bag_geometry.py`、`tools/rgbd_same_color_scene_test.py` + `tools/run_same_color_cases.sh`、`tools/background_false_candidate_test.py`、`tools/synthetic_transfer_test.py` | 移植重写 | `run_same_color_cases.sh` 的关键约束：**每个用例重启一次生产节点**，否则世界状态里上一用例的事实会被算到当前用例头上 |
| 帧率/bag 审计 | `tools/bag_stamp_audit.py`、`tools/flicker_measure.py`、`tools/measure_fact_availability.py`、`tools/measure_stage_timing.py` | 直接复用 | |

### 3.10 `docs/audit/*` 的审计结论

| 文档 | 可继承的结论 | 标注 |
|---|---|---|
| `docs/audit/dds_frame_delivery.md` | **一帧都不出 = DDS 投递问题，不是相机问题**；SHM 512 MB 后实测 15.00 Hz、丢帧 0%；所有参与者必须用同一份 DDS 配置 | **直接复用（结论）** |
| `docs/audit/w1_c1_camera_throughput.md` | 原始帧率记录（2.90/1.16 Hz 等）+ 三条假设证伪的**原始数据**可复用；**结论（USB 自动挂起）已被上一行推翻**，见 NVWA-AUDIT-002 | 仅作参考（数据可用，结论作废） |
| `docs/audit/perf_depth_snapshot.md` | 单帧 `DepthImage` 共享消除逐候选整幅深度复制；分段耗时基线 `scan 2.0/2.9、roi 8.1/11.8、semantic 8.0/8.5、total 25.3/29.7 ms（p50/p95）` | 直接复用（手法与基线） |
| `docs/audit/geometry_gate_evidence.md` | 三层闸门（颜色连通域 → 三维实例 → 几何证据）与两条同时成立的验收判据；证据等级 SYNTHETIC / REAL_REPLAY / HARDWARE_VERIFIED 的口径 | 直接复用（结构）；其点数上限数字已过期（NVWA-AUDIT-013） |
| `docs/audit/same_color_scenes.md` | 9 个同色用例表（8 PASS / 1 FAIL `tilted`）；「撞上限时继续走完整片区域，只标记不再收集」 | 直接复用 |
| `docs/audit/field_test_20261121.md` | A 组 15.01 Hz + 60/60 配对 PASS；C 组长边 +25 mm FAIL；点数上限按构拒掉合法目标的完整推演 | 直接复用（数据） |
| `docs/audit/camera_only_real_geometry.md` | 真实 bag **没有** `base_link→rgb_camera_link` TF（`/tf=0`）；真实内参 1280×720 fx 606.349 ≠ `vision.yaml` 848×480 fx 447.0 | 直接复用（事实） |
| `docs/audit/handheld_mode.md` | 手持模式三种「上」方向必须分清；`camera_optical_frame` 的 +Z 不是「上」；顶面/侧面尺寸相同 → 错得无声 | **直接复用** |
| `docs/audit/review_round3.md` | 外参缺平移 → 目标位置带 10 cm 系统偏差（0.10 m 安装、光轴系 (0,0,1)：1.00 m 错 → 1.10 m 对）；`usable()` 四条件 | **直接复用** |
| `docs/audit/logo_pose_authority.md` | `bearing_only_pose()` 把 `valid` 硬写 `false` → `relative_pose` 恒无效、`x/y` 恒 NaN；修法是「一个事实，所有出口派生」 | 直接复用（教训） |
| `docs/audit/vision_end_to_end_gap_matrix.md` | 5.2「不是 DDS 丢帧，是发布端帧率与帧龄预算」的四层分隔量法；5.3 时间戳冻结的根因与判据未放松 | 直接复用 |
| `docs/audit/w1_c0_request_rate_audit.md` | 限流是滑动窗口不是令牌桶；根因是残留进程导致重复请求 | 直接复用（方法）；其常量 `max_events=5` 已过期（现为 15，`node.cpp:790`） |
| `docs/audit/rules_v3_diff.md` | 逐条 V2→V3 数值差异表（§1/§4 可信）；§3 已过期、§5 给出歧义项 | 仅作参考（见 NVWA-AUDIT-012） |
| `docs/audit/top_orientation_evidence.md`、`top_face_flip_audit.md`、`v3_protection_rules.md`、`v3_stone_socket.md`、`v3_match_readiness.md`、`multi_instance_identity.md`、`pnp_deployment_audit.md`、`vision_traceability.md`、`volleyball_reuse_review.md` | 各自模块的现状/差距/阻塞口径 | 仅作参考 |
| `docs/error/README.md` | E-01（`point_cloud:=false` 单关 → 相机根本不启动，代价 18 小时）、E-02、E-03、E-05、E-07、E-08、E-09、E-10、E-11 | **直接复用**（现场排障树，价值极高） |
| `docs/serial_protocol.md`、`docs/architecture.md`、`docs/rules_alignment.md`、`docs/ros_interfaces.md`、`docs/calibration.md`、`docs/performance.md` | 协议/架构/接口/标定口径 | 仅作参考（新工程 `docs/architecture` 另有设计） |

---

## 4. 不能迁移的东西

### 4.1 带绝对路径的配置（会在新工作区直接失效）

| 位置 | 内容 | 证据 |
|---|---|---|
| `src/custom/perception/meic_logo_pnp/config/logo_pnp.yaml:7` | `model: /data/workspace/models/logo/best.engine` | 且 `models/logo/` **在本仓库不存在**（`ls models/` 只有 `stone/`） |
| `src/custom/perception/meic_logo_pnp/launch/logo_pnp.launch.py:66` | `MODEL_DIR = '/data/workspace/models/logo'` | 同上 |
| `src/custom/control/meic_vision_servo/config/servo_logo9.yaml:15` | `path: "/data/workspace/models/logo/best.onnx"` | 同上 |
| `src/action/bringup/meic_vision_bringup/launch/real_kinect.launch.py:79-80` | `source /data/RGBD/azure_kinect_ws/install/setup.bash`、`source /data/workspace/nvwa_vision/install/setup.bash` | 两处硬编码工作区 |
| `src/action/bringup/meic_vision_bringup/launch/nvwa_all_vision.launch.py:9-10` | `logo_model_path:=/data/workspace/models/logo/best.onnx`、`stone_model_path:=/data/workspace/models/stone/best.onnx` | 硬编码 |
| `tools/run_pipeline_probe.sh:5`、`tools/measure_ingest_rate.sh:5` | `ROOT=/data/workspace/nvwa_vision` | 硬编码 |
| `tools/start_vision.sh:36` | `DRIVER_WS="${NVWA_K4A_WS:-/data/RGBD/azure_kinect_ws}"` | 有环境变量兜底，但默认值不可移植 |
| `src/common/meic_vision_common/test/test_rules_v3_snapshot.cpp:6` | 注释中的 `/data/workspace/V3.pdf` | 只影响可追溯性 |
| `src/action/bringup/meic_vision_bringup/config/vision.yaml:9,12` | `source: docs/rules/robocon2026_jingsai_rules_V2.pdf`、`meic_vision/rules.py` | **两个路径都不存在**（`find . -name rules.py` 空；`docs/rules/` 不存在） |

新工程必须按 `AGENTS.md §6` 改成 `field/official_reference/rules_v3.yaml` + 生成物单一来源。

### 4.2 硬编码相机型号/内参参数

| 位置 | 内容 | 为什么不能迁移 |
|---|---|---|
| `src/action/bringup/meic_vision_bringup/config/vision.yaml:52,61` | `intrinsics: {fx: 447.0, fy: 447.0, cx: 424.0, cy: 240.0, width: 848, height: 480}`（头、腕各一份，**腕部写的是和头部一样的 848×480**） | 真实 bag 是 1280×720 / fx 606.349（`docs/audit/camera_only_real_geometry.md` §2）。`vision.yaml` 自己就写了「硬编码内参会在换分辨率时静默错 2 倍」。**新工程只允许从 `CameraInfo` 取，不允许有 YAML 默认值** |
| `src/action/bringup/meic_vision_bringup/config/vision.yaml:44-46` | `head_camera_to_base: {translation: [0.22, 0.00, 1.28], rpy: [-1.5707963, 0.0, -1.5707963]}` | 注释自称「D435i 光学系典型装法」「必须用标定脚本实测替换」。它是 `head_camera_to_base` 但写的是 **D435i**，机型与头部 azure_kinect 不符 |
| `src/action/bringup/meic_vision_bringup/config/vision.yaml:17-21` | `frames.head_camera: head_camera_link` | 与 Azure Kinect 实际 `rgb_camera_link` 不符 → E-11 复发路径（NVWA-AUDIT-004） |
| `src/custom/control/meic_vision_servo/config/servo.yaml:79,85` | `logo_width_m: 0.20`、`target_range_m: 0.80` | 物理尺寸/任务距离混在算法配置里；新工程应由 `field/geometry` 或任务参数给 |
| `src/action/bringup/meic_vision_bringup/launch/real_kinect.launch.py:31,54,156-160` | `color_resolution` 默认 `720P`、`depth_mode` 默认 `WFOV_UNBINNED`、`fps` 默认 `15`、`UNBINNED_FPS` 只允许 5/15 | 型号耦合 + E-02 的踩坑记录；新工程应做成驱动参数校验表而不是散落在 launch 里 |
| `src/custom/perception/meic_vision_stone/scripts/stone_preview_geometry.py:1` | 「V3 **assumed** 210 mm diameter」 | 台架脚本，明确是假设值 |

### 4.3 已被新方案取代 / 只在本机成立的实验代码

| 对象 | 位置 | 判断依据 |
|---|---|---|
| `drivers/azure_kinect_ros_driver`（vendor） | `drivers/azure_kinect_ros_driver/` | 第三方驱动，`package.xml` 依赖 `K4A`；新工程应通过 `nvwa_tr/nvwa_tr_camera` 适配而不是 vendor 进来 |
| `volleyball_project/`（`stone.pt`、`assets/export.py`、EKF/landing_predict 等） | `volleyball_project/` | `docs/audit/volleyball_reuse_review.md` 已逐文件判定：无人机飞行/击球模型「不适用」，`main1.cpp`/`usart`/相机 SDK「不迁移控制线程、通信或设备所有权」 |
| `meic_vision_stone`（Python 台架预览） | `src/custom/perception/meic_vision_stone/` | 4 个脚本、0 测试，自称「read-only optical-frame; no grasp facts」（`stone_camera_preview.py:62`）；五色石正式能力在新工程应由 `nvwa_br/nvwa_br_perception/ball_detector` + `nvwa_common/nvwa_geometry` 承担 |
| `meic_logo_pnp` 的 YOLO-**Pose**-9 点链路 | `src/custom/perception/meic_logo_pnp/` | 与 `meic_vision_servo` 的 YOLO-bbox 像素链路**功能重叠**，且 `docs/audit/logo_pose_authority.md` 记录了「两条 PnP 结果路径对权威性/失败语义不一致」这一缺陷。新工程应只保留一条（`nvwa_br/nvwa_br_perception/meic_logo`），另一条仅作参考 |
| `chassis_align`（整模块） | `src/custom/control/meic_vision_servo/include/meic_vision_servo/chassis_align.hpp` + `src/chassis_align.cpp` | 除自身与其 `test_chassis_align.cpp` 外**零引用**（`grep -rn "ChassisAlign" src/ --include=*.cpp --include=*.hpp` 只命中定义、`servo_node` 之外无调用者）；注释却写「输出交给 VelocityArbiter 统一仲裁」——见 NVWA-AUDIT-019 |
| `records*/`、`logs/`、`build/`、`install/`、`log/`、`docs/video`、`*.mp4`/`*.mkv`、`calli.pdf` | 仓库根 | 设备/构建产物，不可迁移 |
| `src/common/meic_vision_common/src/terminal.cpp` 的 ANSI 面板 | `terminal.cpp`（含 V2 硬编码，见 NVWA-AUDIT-005） | 交互面板逻辑可参考，但文案必须重写 |

### 4.4 R7 内部文档的过期结论（不可作为迁移依据）

- `docs/audit/w1_c1_camera_throughput.md` §5/§8「首要嫌疑 USB 自动挂起、BLOCKED 需 root」——已被 `docs/audit/dds_frame_delivery.md` 证伪。
- `docs/audit/rules_v3_diff.md` §3「`rules.hpp` 当前仍是 V2 常量」——同一文件 §4 已写迁移完成，`rules.hpp:73-75` 实际是 V3。
- `docs/audit/geometry_gate_evidence.md:58`、`docs/audit/camera_only_real_geometry.md` §4「点数超过上限 **20000**」——代码已是 `200000`（`geometry_segmentation.cpp:248-249`）。
- `docs/audit/w1_c0_request_rate_audit.md` §1「`node.cpp:741` 构造 `limiter_(5, 1.0)`」——现为 `node.cpp:790 limiter_(15, 1.0)`。

---

## 5. 未核实项（写清缺什么才能验）

| 项 | 状态 | 缺什么 |
|---|---|---|
| R7 的 1131 个用例是否**当前全部通过** | `NOT_VERIFIED` | 本轮按"只读审计"约束**未跑构建/测试**；`git status` 有 196 条未提交改动，历史通过记录（如 `rules_v3_diff.md:78` 的 971 tests）已不能代表当前 HEAD |
| `meic_vision_stone` / `meic_logo_pnp` 的 Python 测试实际覆盖 | `NOT_VERIFIED` | `add_test` 里 3 个 pytest 目标（`logo_pnp/CMakeLists.txt:67-78`）未执行，无法给出用例数 |
| `docs/audit/*` 中标 `SYNTHETIC` 的结论在真机是否成立 | `NOT_VERIFIED` | 真机/录包；R7 自身多份文档已把 `REAL_REPLAY`/`HARDWARE_VERIFIED` 标为未做 |
| 五色石（`O_ball`）在 V3 0.210 m 半径下的检测精度 | `NOT_VERIFIED` | `docs/audit/rules_v3_diff.md:88-89` 自认「没有任何真机测量」 |
| `nvwa_update`（R8）的任何结论 | 未审计 | 本轮范围外 |
