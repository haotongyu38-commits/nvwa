# nvwa_br_perception_core（C++17 / ament_cmake）

> BR 视觉栈的**算法核心**：六个已知模型配准算子 + 传递区算子 + TTL 世界状态编排 +
> 边沿事件 + 时序跟踪 + 视角规划 + 180 s 节拍账。
> **不含一行 ROS 代码** —— 整条感知链可以在没有 ROS、没有相机的机器上编译、单测与离线回放。

---

## 1. 包定位

| 层级 | 说明 |
|---|---|
| 感知层（算法，C++17） | 算子、世界状态编排、事件派生、跟踪、视角规划、节拍账 |
| 上游 | `nvwa_facts`（规则 / 契约 / 几何 / 颜色 / 配置 / 世界状态表 / TF 替身） |
| 下游 | `nvwa_br_detector`（ROS 收发）、`nvwa_devtools`（离线工具） |

依赖是**单向**的：本包只 `#include` `nvwa_facts/*.hpp` 与标准库，不引用
detector / devtools / servo / msgs，也不链 `rclcpp`。反向依赖一律禁止 ——
一旦核心库需要 ROS 才能编译，"离线复盘"和"赛前笔记本单测"这两条救命路径就同时没了。

## 2. 职责边界

|  做 |  不做 |
|---|---|
| 把已知几何模板配准到 ROI 观测上 | 订阅话题 / 读相机 / 收 `PointCloud2` |
| 输出三值真相 + 残差 + 置信度 + 来源等级 | 选目标、排顺序、发动作（行为树的事） |
| 维护带 TTL 的世界状态表 | 持有任务状态机（无 `S_*`） |
| 强制 I1 / I2 / I5 三条不变量 | 串口 / 下位机 / 电机（`nvwa_tr_servo` 的事） |
| 给出"站哪看、抬多高"的建议 | 决定去不去 |

## 3. 目录结构与构建

```
nvwa_br_perception_core/
├── include/nvwa_br_perception_core/
│   ├── operators.hpp     # O_box / O_top / O_slot / O_hole / O_ball / O_tag
│   ├── transfer.hpp      # O_transfer：传递区散件（R1 修正后 BR 的主输入）
│   ├── preprocess.hpp    # 2D 色度连通域 + ROI 点云清洗 + 深度图反投影
│   ├── pipeline.hpp      # 编排：I1 静止门控 / I2 龄期降级 / I5 预测校验 / 快照
│   ├── events.hpp        # 边沿触发的事件派生（去抖）
│   ├── tracking.hpp      # 3D 时序融合（EMA + 多帧确认）
│   ├── botsort.hpp       # 2D 关联（BoT-SORT 风格，MIT）
│   ├── view.hpp          # 视角规划器：可观测域 -> 站位与举升建议
│   ├── budget.hpp        # 180 s 节拍账（可反解"要多快才够"）
│   └── detail.hpp        # 包内小工具（不属于对外契约）
├── src/*.cpp             # 与头文件一一对应
├── script/
│   ├── budget_report.cpp      -> 可执行 meic_vision_budget（节拍账报告）
│   └── preprocess_bench.cpp   -> 可执行 nvwa_br_perception_core_bench（2D 预处理基准）
├── test/test_*.cpp       # ament_add_gtest，110 个用例
└── CMakeLists.txt / package.xml
```

```bash
cd /data/workspace/nvwa_vision && source /opt/ros/humble/setup.bash
colcon build --packages-select nvwa_br_perception_core --cmake-args -DBUILD_TESTING=ON
colcon test  --packages-select nvwa_br_perception_core
colcon test-result --test-result-base build/nvwa_br_perception_core --verbose
```

* `-Wall -Wextra -Wpedantic -Werror=return-type` 零告警（全量干净重建验证过）。
* 用例分布：`test_operators` 23、`test_pipeline` 20、`test_view_budget` 19、
  `test_preprocess` 18、`test_tracking` 13、`test_events` 9、`test_transfer` 8 = **110 条**。

## 4. public API 清单

命名空间统一是 `nvwa_br_perception_core`（头文件内 `namespace common = nvwa::facts;`）。
所有几何量单位是 **米 / 弧度 / 秒**；坐标系一律写在类型里（`Pose3::frame_id`），
**进入世界状态表的事实必须已经变到 `base_link`**（由 pipeline 负责，算子不做变换）。

### 4.1 `operators.hpp`

```cpp
using ColorProbe = std::function<std::vector<common::color::Rgb>(
    const common::Vec3 & normal, const common::Vec3 & centroid)>;   // 空 = 判不出颜色

struct OperatorPayload {          // 取代 Python 的 dict[str, Any]
  std::optional<Vec3> center, top_center, top_normal;
  std::optional<std::array<double,2>> edge_m;
  std::optional<Dimensions> dimensions;
  std::optional<double> yaw_rad, yaw_normalized_rad, roll_rad, pitch_rad;
  std::optional<TeamColor> color;  std::optional<PieceKind> kind;
  int stack_index = 0;  std::optional<double> plane_rms_m;  int point_count = 0;
  std::optional<UpFace> up_face;   std::vector<FaceObservation> faces;
  std::optional<FlipPlan> flip;    std::optional<bool> matches_target;
  std::optional<TowerState> state; std::string state_text;
  std::optional<double> height_m, top_edge_m, footprint_m, verticality_deg;
  bool verticality_valid = false;
  std::vector<Vec3> layer_centers; std::vector<std::string> layers;
  std::vector<double> delta_z_m, expected_delta_z_m;
  std::optional<UpFace> top_face;  std::optional<double> tilt_residual_deg;
  std::optional<double> radius_m, inlier_ratio, circle_rms_m, sphere_rms_m;
  std::optional<double> hole_offset_m;  std::optional<bool> seated;
  std::string tag_id;  std::optional<Pose3> pose;  std::optional<double> reprojection_rms_px;
  std::string state_label() const;             // payload 的塔状态文本（唯一收敛点）
};

struct OperatorResult {
  std::string operator_name;
  common::TruthValue truth = common::TruthValue::UNKNOWN;
  std::optional<common::FitQuality> quality;
  OperatorPayload payload;
  std::optional<common::UnknownReason> reason;
  double confidence() const;                   // 无 quality -> 0
  common::SourceLevel source_level() const;    // 无 quality -> L3_PRIOR（不是 L0）
  double residual() const;                     // 无 quality -> +inf
  bool ok() const;                             // 只有 TRUE 才算可用（FALSE 也不可用）
  std::string to_json() const;
};

OperatorResult make_unknown(const std::string& op, const std::string& code, const std::string& detail);
OperatorResult make_failed (const std::string& op, double residual, double limit,
                            const OperatorPayload& payload, const std::string& code = "RESIDUAL_EXCEEDED");
OperatorResult make_accepted(const std::string& op, double residual, double limit,
                             const OperatorPayload& payload,
                             common::SourceLevel level = common::SourceLevel::L0_ROI_3D);
```

| 类 | 主要接口 |
|---|---|
| `BoxOperator` | `BoxOperator(const config::BoxOperatorConfig&)`；`OperatorResult fit(const std::vector<Vec3>& roi_points, std::optional<double> view_angle_deg, int top_pixels, TeamColor color = UNKNOWN) const`；`double edge_m() const` |
| `TopFaceOperator` | `TopFaceOperator(const config::TopOperatorConfig&, const color::ChromaticityColorModel&)`；`OperatorResult analyze(const std::vector<Vec3>&, std::optional<double> view_angle_deg, const ColorProbe&, std::optional<TeamColor> target_color) const`；`double edge_m() const` |
| `SlotOperator` | `SlotOperator(const config::SlotOperatorConfig&)`；`OperatorResult inspect_cloud(const std::vector<Vec3>&, double base_z_m, std::optional<double> view_angle_deg, UpFace top_face = UNKNOWN) const`；`OperatorResult inspect_layers(const std::vector<OperatorResult>& layers) const` |
| `HoleOperator` | `HoleOperator(const config::HoleOperatorConfig&)`；`OperatorResult fit(const std::vector<Vec3>&, std::optional<double> view_angle_deg) const`；`double radius_m() const` |
| `BallOperator` | `BallOperator(const config::BallOperatorConfig&)`；`OperatorResult fit(const std::vector<Vec3>&) const`；`double radius_m() const` |
| `TagOperator` | `TagOperator(const config::TagOperatorConfig&)`；`OperatorResult validate(const std::string& tag_id, const std::optional<Pose3>&, std::optional<double> reprojection_rms_px) const` |

### 4.2 `transfer.hpp`

```cpp
struct PieceCandidate {
  std::string slot_id;
  std::vector<common::Vec3> points;              // base_link 系
  common::TeamColor color = common::TeamColor::UNKNOWN;
  std::optional<double> view_angle_deg;
  int top_pixels = 0;
  double stamp_s = 0.0;
  std::optional<std::array<int,4>> image_bbox;   // 允许为空（跟踪层按件降级）
  ColorProbe color_probe;                        // 仅 200 件需要
};

class TransferOperator {
 public:
  TransferOperator(const config::TransferOperatorConfig&, const BoxOperator&, const TopFaceOperator&);
  std::pair<OperatorResult, std::optional<PieceObservation>> analyze(
      const PieceCandidate&, std::optional<TeamColor> target_color = std::nullopt) const;
  const config::TransferOperatorConfig& config() const;
};

std::string piece_state_label(const PieceObservation&);   // "350_RED" / "200_MIXED" / ...
```

### 4.3 `preprocess.hpp`

```cpp
struct ColorComponent {
  common::TeamColor color; std::array<int,4> bbox;  // 闭区间像素框
  int pixel_count; std::array<double,2> centroid_px; double fill_ratio;
  int area_px() const; double edge_px() const;
  bool contains(double x, double y, double margin = 3.0) const;
  std::array<int,4> expanded(double ratio, int width, int height) const;
};

class ImagePreprocessor {
 public:
  ImagePreprocessor(const color::ChromaticityColorModel&, std::vector<double> roi_normalized,
                    int min_pixels, bool prefer_cv2 = true);
  std::string backend() const;                       // "cv2" | "unavailable"
  static bool opencv_backend_available();            // 运行期真跑一次连通域自检
  std::vector<ColorComponent> components(const ImageFrame&, int max_components = 32) const;
  std::array<int,4> roi_pixels(const ImageFrame&) const;  // [x0,x1) x [y0,y1)
  int min_pixels() const;
  const color::ChromaticityColorModel& color_model() const;
};

struct RoiCloud { std::vector<Vec3> points; int input_count; int removed_ground; int removed_outliers; };

class RoiCloudProcessor {
 public:
  RoiCloudProcessor(double voxel_size, double ground_distance_threshold, const Vec3& normal_hint,
                    double ground_max_angle_deg, double ground_min_inlier_ratio,
                    int ground_max_iterations, int outlier_k, double outlier_stddev);
  RoiCloud process(const std::vector<Vec3>&, bool remove_ground = true) const;
};

struct DepthImage { int width; int height; std::vector<float> values; std::string frame_id; };

std::vector<Vec3> depth_to_points(const DepthImage&, const CameraIntrinsics&,
                                  const std::optional<std::array<int,4>>& bbox = std::nullopt,
                                  double unit_scale = 1.0, double max_range_m = 4.0);
std::vector<Vec3> points_in_projected_bbox(const std::vector<Vec3>& points,
                                           const std::array<int,4>& bbox,
                                           const CameraIntrinsics&, const std::string& frame_id,
                                           const std::string& camera_frame);  // 帧名不符抛 tf::FrameMismatch
```

### 4.4 `pipeline.hpp`

```cpp
class StationarityMonitor {                         // I1
 public:
  explicit StationarityMonitor(double required_s = 0.30, double linear_tolerance_m = 0.010,
                               double angular_tolerance_rad = 0.0175);
  void update(const Pose3& pose, double stamp_s);
  double stationary_for(double now_s) const;        // 从未收到位姿 -> 0.0
  bool is_stationary(std::optional<double> now_s = std::nullopt) const;
  double required_s() const;  void reset();
};

class VisionPipeline {
 public:
  explicit VisionPipeline(const config::VisionConfig&, TeamColor team = TeamColor::RED);

  // 只读访问（detector 侧要用 color() 建 ImagePreprocessor）
  const config::VisionConfig& config() const;   TeamColor team() const;
  const color::ChromaticityColorModel& color() const;
  const BoxOperator& box() const;      const TopFaceOperator& top_face() const;
  const SlotOperator& slot() const;    const HoleOperator& hole() const;
  const BallOperator& ball() const;    const TagOperator& tag() const;
  const TransferOperator& transfer() const;  const PieceTracker& tracker() const;
  const EventDeriver& events() const;  const StationarityMonitor& stationarity() const;
  const WorldStateTable& world() const;  WorldStateTable& mutable_world();
  const tf::FrameGraph& frames() const;

  void update_base_pose(const Pose3&, double stamp_s);                       // I1 输入
  std::pair<std::vector<PieceObservation>, std::vector<OperatorResult>>
       observe_transfer(const std::vector<PieceCandidate>&, double now_s);
  void observe_empty(SlotGroup, const std::string& slot_id, double now_s, double confidence,
                     SourceLevel = SourceLevel::L1_2D_DEPTH);                // 越界抛 invalid_argument
  OperatorResult observe_tower(const std::string& tower_id, const std::vector<Vec3>&,
                               std::optional<double> view_angle_deg, double now_s,
                               UpFace top_face = UpFace::UNKNOWN);
  OperatorResult observe_top_face(const std::string& slot_id, const std::vector<Vec3>&,
                                  std::optional<double> view_angle_deg, double now_s,
                                  const ColorProbe& = ColorProbe{});
  OperatorResult observe_hole(const std::string& pedestal_id, const std::vector<Vec3>& rim_points,
                              std::optional<double> view_angle_deg, double now_s);
  OperatorResult observe_ball_placed(const std::string& pedestal_id, const std::vector<Vec3>&,
                                     double now_s,
                                     const std::optional<OperatorResult>& hole_result = std::nullopt);
  OperatorResult observe_tag(const std::string& tag_id, const std::optional<Pose3>&,
                             std::optional<double> reprojection_rms_px, double now_s);

  TruthValue verify_prediction(const std::string& slot_id, double now_s,
                               const std::string& expected_state,
                               const std::vector<double>& expected_delta_z_m = {},
                               const std::optional<OperatorResult>& observed = std::nullopt,
                               double dz_tolerance_m = 0.010);               // I5

  PerceptionSnapshot snapshot(double now_s);                                 // I2 + 事件 + 打包
  std::tuple<bool,int,int> protected_towers(double now_s) const;             // 3.6.1 视觉侧
  SlotRecord slot_record(SlotGroup, const std::string& slot_id, double now_s) const;
  SlotRecord slot_record(const std::string& group, const std::string& slot_id, double now_s) const;
  std::optional<OperatorResult> last_result(const std::string& key) const;
};
```

### 4.5 `events.hpp` / `tracking.hpp` / `botsort.hpp`

```cpp
class EventDeriver {
 public:
  explicit EventDeriver(const config::EventConfig& = {});
  std::vector<VisionEvent> derive(double now_s, const std::vector<TowerObservation>&,
                                  const std::vector<PieceObservation>&, TeamColor,
                                  const WorldStateTable&);
  void reset();  void reset_slot(const std::string& slot_id);
};

class PieceTracker {
 public:
  explicit PieceTracker(const config::TrackingConfig& = {});
  std::vector<PieceObservation> update(const std::vector<PieceObservation>&, double now_s);
  void reset();  void reset_slot(const std::string&);  std::size_t track_count() const;
};

struct BoxDetection { std::string slot_id; std::array<double,4> tlbr; double score; int class_id; };
struct TrackAssignment { std::string slot_id; int track_id; int hits; };

class BoTSortRealtimeTracker {
 public:
  explicit BoTSortRealtimeTracker(const config::TrackingConfig&);
  std::vector<TrackAssignment> update(const std::vector<BoxDetection>&);   // 8 维卡尔曼 + 两阶段 IoU
  std::size_t track_count() const;
};
```

### 4.6 `view.hpp` / `budget.hpp`

```cpp
struct ObservabilityDomain {
  std::string operator_name;
  double min_view_angle_deg, max_view_angle_deg, min_distance_m, max_distance_m;
  int min_pixels;  double target_size_m;  bool requires_above;  std::string preferred_camera;
  std::optional<double> gamma_for(double cam_h, double target_z, double horizontal_m) const;
};
//! 由算子门限**派生**可观测域（单一真值来源：γ 上下限/像素门限取自 OperatorsConfig）
std::map<std::string, ObservabilityDomain> domains_from_operator_config(
    const common::config::OperatorsConfig & operators);
//! 默认可观测域 == domains_from_operator_config(OperatorsConfig{})（不另存一份手写数值表）
std::map<std::string, ObservabilityDomain> default_domains();   // box/top/slot/hole/ball/transfer

class ReachabilityModel { public: virtual ~ReachabilityModel() = default;
                                  virtual bool can_reach(const Vec3&) const = 0; };
class SphereReachModel : public ReachabilityModel { /* 解析近似，真机换 IK 打表 */ };

struct CylinderObstacle { Vec3 center; double radius_m, height_m; std::string label;
                          static CylinderObstacle for_tower(const Vec3&, double base_z_m, double height_m,
                                                            const std::string& label = "tower"); };
bool segment_hits_cylinder(const Vec3& origin, const Vec3& target,
                           const CylinderObstacle&, double clearance_m = 0.10);

struct ViewGoal { std::string operator_name, camera; Vec3 base_position;
                  double base_yaw_rad, distance_m, azimuth_deg, gamma_deg;
                  int expected_pixels; double camera_height_m, score;
                  std::string notes; std::string to_json() const; };

class ViewPlanner {
 public:
  explicit ViewPlanner(const config::ViewPlannerConfig& = {},
                       const config::OperatorsConfig& = {});   // 域由 operators 派生
  static ViewPlanner from_vision_config(const config::VisionConfig&);   // 生产代码用这个
  void set_domains(std::map<std::string, ObservabilityDomain>);
  void set_camera_heights(std::map<std::string,double>);
  void set_intrinsics_fx(double);
  void set_head_forward_offset(double);  void set_wrist_stand_back(double);
  std::vector<ViewGoal> plan(const std::string& op, const Vec3& target,
                             const std::optional<Pose3>& current_base = std::nullopt,
                             const std::vector<CylinderObstacle>& = {},
                             const std::string& last_camera = "") const;   // 未定义算子抛 out_of_range
  std::string diagnose(const std::string& op, const Vec3& target,
                       const std::vector<CylinderObstacle>& = {}) const;
  double confidence_target(const std::string& op) const;   int max_attempts() const;
};

struct Leg { std::string name; double seconds; bool scalable; std::string note; };
struct TowerCycle { std::string level; std::vector<Leg> legs;
                    double total_s() const; double scalable_s() const; double fixed_s() const;
                    double scaled(double factor) const;  std::string table() const; };
struct Scenario { std::string name; std::vector<std::string> towers; bool with_stone, legal;
                  double total_s, budget_s; double slack_s() const; bool feasible() const; };

class BudgetPlanner {
 public:
  explicit BudgetPlanner(const config::BudgetConfig& = {});
  TowerCycle tower_cycle(const std::string& level = "L1", bool first_tower = true) const;
  std::vector<Leg> stone_legs() const;
  Scenario scenario(const std::string& name, const std::vector<std::string>& towers,
                    bool with_stone, bool legal = true, const std::string& note = "") const;
  std::vector<Scenario> scenarios() const;
  double required_scale(const std::vector<std::string>& towers, bool with_stone) const;
  std::string report() const;
};
```

## 5. 七个算子

| 算子 | 已知模型 | 回答什么 | 关键判据（规则来源） |
|---|---|---|---|
| `O_box` | 350³ 顶面 | 350 件在哪、偏航、压着几层 | 平面 RMS ≤3 mm；边长 350±20 mm（术语 11/12） |
| `O_top` | 200³ 六面 | **哪个面朝上、翻哪侧能得到目标色** | 纯色 ≥0.85；半红半蓝 0.35–0.65；灰区弃权（术语 13 / 4.1.4 / 3.5.8） |
| `O_slot` | 350/350/200 栈 | 层数、层序、垂直度、包络 | 总高 0.35/0.70/0.90；顶层宽 0.20 或 0.35；包络 ≤0.55（3.5.1 / 3.5.2 / 8.1.6b） |
| `O_hole` | Ø180 圆环 | 中央基座座孔在哪 | 圆 RMS ≤2 mm、r=90±2 mm、γ≤25°（术语 20） |
| `O_ball` | R100 球 | 五色石球心 | RANSAC 内点 ≥0.60、R=100±3 mm（术语 14） |
| `O_tag` | AprilTag/ArUco | 自身定位自检（**只给 L2，禁止精放**） | 重投影 ≤1.5 px |
| `O_transfer` | 传递区散件 | 是 350 还是 200、颜色、朝向、可抓性 | 先量顶面边长再派发（3.4.5） |

方法论：不做"检测任意物体"，而是"把已知模板配准到观测"

```
T* = argmin_T Σ ρ(‖proj(T, model) − observation‖)      conf = exp(−(r/r0)²)
```

所以：不做全图欧式聚类、不做深度学习、不做 3D 重建、不用雷达识别积木。

## 6. 五条不变量的落地位置

| | 不变量 | 实现 |
|---|---|---|
| **I1** 观测即静止 | `StationarityMonitor`（`pipeline.cpp`）从**底盘位姿**自己量静止时长（位移 >10 mm 或转角 >1° 重新计时），不接受调用方自报；`observe_transfer` / `observe_top_face` 未满足时直接给 `UNKNOWN` + `NOT_STATIC`，**连算都不算** |
| **I2** 相对优先 + 龄期 | `VisionPipeline::apply_age_gate`：超 `pose_max_age_s`(100 ms) 的事实**在数据上**降为 `L3_PRIOR`、置信度归零 -> `PieceObservation::graspable()` 自然变 false |
| **I3** 置信显式 | 每条事实带 `confidence` + `SourceLevel`；`allows_precise_placement()` 只对 L0 为真 |
| **I4** 不可观测即弃权 | 六个算子的 `ViewRequirement::observable()` 不满足 -> `UNKNOWN` + 理由码，**绝不降级成 FALSE** |
| **I5** 预测-观测一致 | `VisionPipeline::verify_prediction` 返回 `TRUE/FALSE/UNKNOWN`；`UNKNOWN` 只追加 `LOW_CONFIDENCE`，**不得**降格成"预期失败" |

## 7. 世界状态表与事件

* 启动时把 `vision.yaml` 的 `world_slots`（transfer / pedestal / robot_pose）+ `towers` 全部
  预注册成 `UNKNOWN`（可穷举）。**储存区与 5×5 棋盘不注册**（R1：那是 TR 的事，
  注册进来会让行为树派发非法任务）。
* 写 `UNKNOWN` 时同时把来源等级降到 `L3_PRIOR`（`write_unknown`）：只改 state 而保留 L0
  会让消费者误以为仍可用。
* 事件**边沿触发**（`EventDeriver` 记住上一次判定）；`LOW_CONFIDENCE` 带去抖；
  `NO_TOP_AVAILABLE` 只在传递区**全部槽位都不是 UNKNOWN** 时才允许报（否则开赛第一帧就误报）。

## 8. 视角规划器

```cpp
ViewPlanner planner(config.view);
planner.set_camera_heights({{"head", 1.28}, {"wrist", 1.30}});
planner.set_intrinsics_fx(config.cameras.head.intrinsics.fx);

auto goals = planner.plan("top", target_map, base_pose, obstacles, "head");  // 已按代价排序
if (goals.empty()) {
  std::cout << planner.diagnose("top", target_map) << '\n';   // 具体哪一条不满足
}
```

由几何直接得出的三条结论（都写成了用例）：

| 结论 | 推导 |
|---|---|
| 头部相机 1.28 m **看不到** L1 塔顶（1.50 m） | `z_target > z_camera` -> 视线从下往上 -> 顶面不可见（不是"看不准"） |
| 中央基座座孔（1.70 m）在 0.95 m 臂展下**够不到** | 肩 0.75 + 臂 0.95 = 1.70 是理论极限，俯视还要余量；`diagnose` 给 `OUT_OF_REACH` |
| `O_top` 必须**斜视**（15°–55°） | 朝上是半红半蓝时纯色面是竖直的；近垂直俯视看不到，判不出翻哪侧 |

## 9. 节拍账

```bash
ros2 run nvwa_br_perception_core meic_vision_budget            # 走四级回退找 vision.yaml
ros2 run nvwa_br_perception_core meic_vision_budget /path/to/vision.yaml
```

按 V2 规则算出的结论（参数全来自 `scheme.budget`，出厂值是保守初值，**必须真机实测替换**）：

| 情景 | 用时 | 判定 |
|---|---|---|
| 1 塔（L1） | 90.5 s | 可行 |
| 1 塔 + 石 | 125.8 s | **违规**（3.6.1 保护法则是资格，不是加分项） |
| 2 塔（L1+L1公共） | 171.0 s | 可行，余量 9.0 s |
| **2 塔 + 石** | **206.2 s** | **超时 26.2 s** -> 抓取/放置需整体快 1.19 倍 |
| 2 塔（L2+L2）+ 石 | 214.2 s | 超时（多两次阶梯） |
| 3 塔 + 石 | 286.8 s | 超时 |

## 10. 性能（实测）

`nvwa_br_perception_core_bench 640 480 60`，本机（32 核迷你主机，`-DCMAKE_BUILD_TYPE=Release`）：

| 阶段 | 实测 | 预算/门禁 |
|---|---|---|
| `ImagePreprocessor::components`（640×480，含色度分类 + 4 邻域连通域 + 统计） | **3.6 ms/帧**（5 次 3.57–3.63 ms） | 50 ms（硬门禁；`test_preprocess` 里也打印 BENCH 行，实测 3.90 ms） |
| 同上 848×480 | 4.70 ms/帧 | 50 ms |
| `depth_to_points`（9 万点） | **0.36 ms**（BENCH 行 0.34 ms） | 30 ms |

同一台机器上用默认构建类型（不指定 `CMAKE_BUILD_TYPE`）实测 640×480 为 4.1 ms/帧
（3.6–5.0 ms 波动）—— 仍然远低于门禁，说明性能来自"用 OpenCV 的连通域 + 整块算术"，
而不是靠编译器优化。

两条必须避开的写法陷阱（都由用例守着，退化即挂）：
1. 2D 连通域走**逐像素解释执行 BFS**：848×480 一帧 399 ms（Python 版实测）；
   现在只用 `cv::connectedComponentsWithStats(connectivity=4)`。
2. 点云**逐点构造对象**：40 万点 417 ms；现在只做纯算术反投影（`depth_to_points`）
   与整块投影裁剪（`points_in_projected_bbox`），没有逐点对象/分配。

## 11. 与 Python 版差异

迁移保留了 Python 版的全部行为与判据，以下是**有意不同**的地方（逐条附原因）：

1. **删除 API**：`ImagePreprocessor` 的纯 Python BFS 回退后端不移植。传
   `prefer_cv2=false` 时 `backend()` 返回 `"unavailable"`、`components()` 返回空
   （不抛异常、也不偷偷改用 OpenCV）。后端可用性两处显式检查：CMake 里
   `find_package(OpenCV REQUIRED COMPONENTS core imgproc)`，运行期
   `opencv_backend_available()` 真跑一次连通域自检。
2. **`payload` 从 `dict[str, Any]` 改为强类型 `OperatorPayload`**：键拼错从"运行期取到
   None"变成编译错误；"本算子没填这个字段"用 `std::optional` 显式表达。
3. **轨迹编号撞号的修复**（Python 缺陷）：Python 里 2D 关联器（BoT-SORT）与几何降级
   路径各自从 1 开始编号，于是"有框的那件"和"缺框的那件"会同时拿到 `track-001`，
   消费方按 `track_id` 归档时把两条不同轨迹合并成一条（表现为两件的位姿互相打架）。
   C++ 侧在几何路径分配 id 前，先把计数器推到本帧 2D 已用编号之后。
4. **可观测域改为由 `OperatorsConfig` 派生，不再手写一份表**（Python 缺陷）：
   Python 的 `view.default_domains()` 把 γ 范围写死（其中 `slot` 写 75°），而
   `vision.yaml` 里 `O_slot` 的门限是 55° —— 规划器会推荐 `O_slot` 必然判
   `VIEW_UNSATISFIED` 的视角，表现为"规划成功、测量必失败"，且两侧日志都无报错。
   C++ 侧 `domains_from_operator_config(OperatorsConfig)` 从算子门限派生 γ 上下限与
   像素门限（`default_domains()` 就是"喂配置默认值"的那一份），
   `ViewPlanner(config.view, config.operators)` / `ViewPlanner::from_vision_config(config)`
   再从同一份配置取；用例除了逐项比对，还断言"改配置 -> 域跟着变"，堵死"抄一份数字也能过"。
5. **判类容差口径统一**：`TransferOperator` 的判类容差沿用实现值 350 与 200 间距的
   **12%（18 mm）**；Python 注释写的是 10%（15 mm），注释与代码不一致（15 mm 会让
   "被夹爪压住一角、顶面短 12 mm"的 350 件偶发被判成 200 类）。C++ 把 0.12 写成
   具名常量并说明理由。
6. **节拍账表格按终端显示宽度对齐**（CJK 记 2 列）：Python 按字符数补空格，中文段名行
   会与数字列错开，直接粘贴进复盘文档时秒数容易看串行。
7. **世界状态表与快照的遍历顺序**：Python 用 `dict` 插入序，C++ 用 `std::map`（按
   `group`/`slot_id` 有序）。同一帧两次输出的顺序因此更稳定、可 diff；
   `PerceptionSnapshot::graspable()` 的稳定排序结果与插入序无关。
8. **`verify_prediction` 的 `expected_delta_z_m`** 由 tuple 改为 `std::vector<double>`；
   比较语义不变（逐项 |Δ−预期| ≤ `dz_tolerance_m` = 10 mm，元素个数不符即 FALSE）。
9. **异常类型落地**：`observe_empty` 置信度越界抛 `std::invalid_argument`（Python `ValueError`）；
   `points_in_projected_bbox` 帧名不符抛 `tf::FrameMismatch`（Python `ValueError`）；
   未知算子名/未知塔位/未知基座抛 `std::out_of_range`（Python `KeyError`）。
   这些都是**调用方的编程错误**，ROS 适配层必须在回调边界兜住。
10. **`StationarityMonitor` 由 dataclass 改为构造参数 + 只读访问器**：容差仍默认
    10 mm / 1°、`required_s` 仍来自 `static_before_measurement_s`。
11. **本包内的 Python 实现已删除**（`nvwa_br_perception_core/*.py`、`setup.py`、`setup.cfg`、
    `resource/`、`test/test_nvwa_br_perception_core.py`）：同一个包名不能同时存在 `ament_python`
    与 `ament_cmake` 两种布局；Python 单测的断言逐条转成了 gtest 用例。

## 12. 依赖

| 类型 | 依赖 | 说明 |
|---|---|---|
| 编译 | `ament_cmake`、`yaml-cpp`、`OpenCV(core,imgproc)` | OpenCV 只用于连通域与 `cv::Mat` 包装 |
| 上游库 | `nvwa_facts` | 规则 / 契约 / 类型 / 几何 / 颜色 / 配置 / 世界状态表 / TF 替身 |
| 不依赖 | `rclcpp`、`sensor_msgs`、`cv_bridge`、`PCL`、`Eigen` | 刻意保持"无 ROS、无重依赖也可编译单测" |

## 13. 给下一个包（`nvwa_br_detector`）的接入提示

```cpp
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"

nvwa::facts::config::VisionConfig config =
    nvwa::facts::config::VisionConfig::from_yaml(config_path, team);
nvwa::perception::VisionPipeline pipeline(config, team);
// 图像预处理用的颜色模型直接取 pipeline 里那一份（判据只定义一次）
nvwa::perception::ImagePreprocessor preprocessor(
    pipeline.color(), config.cameras.roi_normalized, config.cameras.min_component_pixels);

// 视角规划器：从**同一份** VisionConfig 构造，可观测域由 operator 门限派生
nvwa::perception::ViewPlanner planner =
    nvwa::perception::ViewPlanner::from_vision_config(config);
```

接入时必须遵守的两条：

1. **回调边界兜住异常**：配置加载（`ConfigError` / `ConfigFileNotFound`）、
   `observe_empty` 的 `invalid_argument`、`points_in_projected_bbox` 的 `FrameMismatch`、
   `config.tower()` 的 `out_of_range` 都可能抛。ROS 回调里一次未捕获异常就等于
   "感知永久停摆"，必须 `try { ... } catch (const std::exception &) { 打 error 日志 }`。
2. **只发事实**：本包的输出（`PerceptionSnapshot`）不含任何速度/动作意图；
   发速度的唯一入口是 `nvwa_tr_servo`。
