# nvwa_facts

> 女娲补天 BR 视觉栈的**规则与基础库**（C++17 / ament_cmake）：V3 规则常量、事实契约、
> 几何/颜色算法、配置解析、TTL 世界状态表、TF 替身、终端面板、标定纯计算。
> **纯计算库，零 ROS 依赖** —— 除 `yaml-cpp` 外不引入任何外部库，可以在没装 `rclcpp`
> 的机器上编译、单测、跑离线回放。

---

## 1. 包定位

| 层级 | 说明 |
|---|---|
| 基础层 | 规则、类型、契约、几何、颜色、配置、世界状态表 — 被感知层、适配层与行为树桥共用 |

这是整个视觉栈里**唯一**允许写"规则数值"的地方。所有出现 `350`、`200`、`0.275`、`180 s`
的代码都必须能追到 `rules.hpp`，并且带条号。

## 2. 职责边界

| 做 | 不做 |
|---|---|
| 把 V2 规则写成常量与派生几何（层心距、场高、座孔环宽） | 写策略（先搭哪座塔） |
| 定义事实类型（`PieceObservation` / `TowerObservation` / `FlipPlan`） | 订阅话题、访问传感器 |
| 三值真相、来源等级、视角门槛、残差置信度 | 决定要不要抓、怎么抓 |
| 归一化色度判据 + 面级（纯色/半红半蓝）判定 | 分配跟踪 ID、跑跟踪器 |
| TTL 世界状态表的容器与过期语义 | 决定状态怎么变 |
| 配置解析 + 与规则的交叉校验 | 硬编码场地坐标 |
| 几何原语（凸包/最小外接矩形/平面/圆/球 + RANSAC） | 整幅点云分段、建图 |

## 3. 目录结构

```
src/common/nvwa_facts/
├── CMakeLists.txt                # ament_cmake，库 nvwa_facts（唯一依赖 yaml-cpp）
├── package.xml                   # format 3，build_type ament_cmake
├── include/nvwa_facts/
│   ├── rules.hpp                 # V2 规则常量（每条带条号）+ 派生几何
│   ├── contracts.hpp             # TruthValue（三值）/ SourceLevel（L0-L3）/ ViewRequirement / FitQuality
│   ├── types.hpp                 # Vec3 / Pose3 / 枚举 / 观测结构 / 快照 / SlotRecord
│   ├── geometry.hpp              # 凸包、最小外接矩形、平面/圆/球 + RANSAC、Rodrigues、体素
│   ├── color.hpp                 # 归一化色度 + 面级判据 + 在线自标定
│   ├── config.hpp                # vision.yaml 解析、四级路径回退、与规则的交叉校验
│   ├── world_state.hpp           # WorldStateTable（TTL、拒绝倒灌）
│   ├── tf.hpp                    # Transform / FrameGraph（tf2 的离线替身）+ require_frame
│   ├── terminal.hpp              # 终端彩色面板
│   └── calibration.hpp           # 内参校验、外参解算、色度阈值建议
├── src/                          # 与头文件同名，一一对应（无 head-only 实现）
│   ├── rules.cpp  contracts.cpp  types.cpp
│   ├── geometry.cpp  color.cpp  config.cpp
│   ├── world_state.cpp  tf.cpp  terminal.cpp  calibration.cpp
└── test/                         # ament_add_gtest
    ├── test_rules.cpp       # 规则常量与派生量 + 契约（三值/等级/视角门槛/置信度）
    ├── test_geometry.cpp    # 矩形/平面/圆/球 RANSAC、垂直度、Rodrigues 符号、体素
    ├── test_color.cpp       # 纯色/半红半蓝/灰区弃权/暗像素/在线自标定
    ├── test_config.cpp      # 四级路径回退 + 全部校验拒绝路径
    ├── test_world_state.cpp # TTL 降级（三级字段齐降）与拒绝倒灌
    └── test_calibration.cpp # 内参合理性、外参往返与旋转一致性、色度阈值
```

> `rules/contracts/types` 也有独立的 `.cpp`：这三者的函数（层心距、三值判定、欧拉角归一……）
> 都是可测的纯逻辑，放进头文件会同时失去"实现与声明分离"和"改动后必须重新编译"的约束。

## 4. 对外 API（其它包的用法）

```cpp
#include "nvwa_facts/rules.hpp"        // namespace nvwa::facts::rules
#include "nvwa_facts/contracts.hpp"    // TruthValue / SourceLevel / ViewRequirement / FitQuality
#include "nvwa_facts/types.hpp"        // Vec3 / Pose3 / 枚举 / 观测 / PerceptionSnapshot
#include "nvwa_facts/geometry.hpp"     // namespace geometry
#include "nvwa_facts/color.hpp"        // namespace color
#include "nvwa_facts/config.hpp"       // namespace config
#include "nvwa_facts/world_state.hpp"  // WorldStateTable
#include "nvwa_facts/tf.hpp"           // namespace tf
#include "nvwa_facts/terminal.hpp"     // namespace terminal
#include "nvwa_facts/calibration.hpp"  // namespace calibration
```

链接方式（CMake）：

```cmake
find_package(nvwa_facts REQUIRED)
target_link_libraries(your_target nvwa_facts)   # yaml-cpp 通过 PUBLIC 依赖传递
```

### 4.1 命名空间与命名

| Python | C++ |
|---|---|
| 模块 `rules` | `nvwa::facts::rules` |
| 模块 `geometry` / `color` / `tf` / `terminal` / `calibration` | 同名嵌套命名空间 |
| 模块 `config` 的类 | `nvwa::facts::config::VisionConfig` 等 |
| 模块 `types` / `contracts` / `world_state` 的类型 | 直接放在 `nvwa_facts` 顶层（它们是被所有模块共用的词汇） |
| 类 / 结构 | `PascalCase`（`PieceObservation`、`VisionConfig`） |
| 函数 / 成员 | `snake_case`（`fit_plane_ransac`、`total_height_m`） |
| 常量 | `UPPER_SNAKE`（`rules::FOUNDATION`、`rules::STONE_DIAMETER_M`） |
| 属性（Python `@property`） | 无参 `const` 成员函数：`TOWER.total_height_m()`、`record.freshness(now)` |

### 4.2 主要类型与函数签名

**rules.hpp**（`namespace rules`）

```cpp
struct BlockSpec  { std::string name; std::array<double,3> edge_m; std::array<double,2> mass_g;
                    int count_total; std::string side_face_pattern; std::string clause;
                    double max_edge_m() const; };
extern const BlockSpec FOUNDATION, MIDDLE, TOP;
inline constexpr double STONE_DIAMETER_M = 0.210;   // V3 207~213 中值
inline const std::array<double,2> STONE_MASS_G{{260.0, 280.0}};

struct TowerSpec  { std::array<double,3> layer_heights_m, layer_edges_m;
                    double total_height_m() const;
                    double center_z(int layer_index, double base_z_m = 0.0) const;
                    std::array<double,2> center_spacings_m() const; };
extern const TowerSpec TOWER;

struct FieldSpec  { /* 场地尺寸 + 派生量 */ double l1_build_floor_z_m() const;
                    double l2_build_floor_z_m() const; double tower_top_z_on_l2_m() const;
                    double central_base_rim_z_m() const; double central_base_hole_radius_m() const;
                    double central_base_rim_annulus_outer_radius_m() const; };
extern const FieldSpec FIELD;
extern const RobotLimits ROBOT;            // br_max_items / tr_max_items / *_max_height_m …
extern const ProtectionSpec PROTECTION;    // towers_required / public_required …
extern const TopOrientationRule TOP_ORIENTATION;   // initial_face_up = "MIXED"（4.1.4）
extern const ScoringSpec SCORING;          // tower_points("L1"|"L2")
extern const MatchSpec MATCH;

extern const std::map<std::string,std::string> CLAUSE;               // 条号表
extern const std::vector<std::string> BR_OBSERVATION_REGIONS;
extern const std::map<std::string,std::string> BR_FORBIDDEN_REGIONS; // storage / board / stone_base
```

**contracts.hpp**

```cpp
enum class TruthValue { TRUE, FALSE, UNKNOWN };
bool to_bool(TruthValue) = delete;              // 刻意禁止：见 §6.1
std::string to_string(TruthValue);
enum class SourceLevel : int { L0_ROI_3D = 0, L1_2D_DEPTH = 1, L2_SINGLE_3D = 2, L3_PRIOR = 3 };
bool allows_precise_placement(SourceLevel);  bool allows_grasp(SourceLevel);
std::string label(SourceLevel);              std::string to_string(SourceLevel);

struct UnknownReason    { std::string code, detail; std::string to_string() const; };
struct ViewRequirement  { std::string name; double max_view_angle_deg, min_view_angle_deg;
                          int min_pixels, min_visible_features;
                          TruthValue observable(std::optional<double> view_angle_deg,
                                                int pixels = 0, int visible_features = 0) const;
                          int min_pixels_at(double distance_m, double fx, double size_m) const; };
struct FitQuality       { double residual, residual_limit, confidence; SourceLevel source_level;
                          static FitQuality from_residual(double r, double limit,
                                                          SourceLevel = SourceLevel::L0_ROI_3D);
                          TruthValue accepted() const; FitQuality downgrade(SourceLevel) const; };
```

**types.hpp**

```cpp
struct Vec3 { double x, y, z;  // + - * / dot cross norm normalized horizontal angle_to_deg as_array []
};
inline const Vec3 Z_AXIS;
struct Pose3 { Vec3 position; double roll, pitch, yaw; std::string frame_id; Pose3 translated(Vec3) const; };
double normalize_yaw_quarter_turn(double yaw);

struct Dimensions; struct CameraIntrinsics;   // pixel_of() -> std::optional<std::array<double,2>>
struct ImageFrame;                            // validate() / pixel() / pixel_region()

enum class TeamColor : int { UNKNOWN=0, RED=1, BLUE=2 };      TeamColor opponent(TeamColor);
enum class PieceKind : int { UNKNOWN=0, HEAVY_350=1, TOP_200=2 };
enum class LayerRole { FOUNDATION, MIDDLE, TOP };
enum class UpFace    { UNKNOWN, PURE_RED, PURE_BLUE, MIXED }; TeamColor up_face_color(UpFace);
                                                              bool usable_for_scoring(UpFace);
enum class TowerState { UNKNOWN, EMPTY, FOUNDATION_PLACED, STACK_READY, COMPLETE,
                        WRONG_ORDER, LEANING, OCCUPIED_OR_INVALID };
enum class SlotGroup  { TRANSFER, TOWER, PEDESTAL, ROBOT_POSE };   // to_string -> "transfer" …
enum class EventCode  { LAYER_OK, TOWER_OK, TOWER_WRONG_ORDER, TOWER_LEANING, SLOT_OCCUPIED,
                        TOP_NEEDS_FLIP, TOP_FACE_MISMATCH, NO_TOP_AVAILABLE,
                        NO_PIECE_IN_TRANSFER, LOW_CONFIDENCE, PREDICTION_MISMATCH, STONE_SEATED };
std::string to_string(...);   // 每个枚举都有；取值与 Python 版逐字一致

struct VisionEvent        { EventCode code; double stamp_s; std::string source_id;
                            double confidence; std::string detail; std::string to_json() const; };
struct TowerSlot          { std::string id, level; bool is_public; Vec3 center_map; double floor_z_m;
                            bool is_public_build_zone() const; };
struct FlipPlan           { bool needed; Vec3 axis; double angle_deg; TeamColor target_color;
                            UpFace current_up; Vec3 source_face_normal; };
struct FaceObservation    { /* name/normal/centroid/point_count/plane_rms_m/up_face/… */
                            bool is_horizontal() const; };
struct PieceObservation   { /* id kind color up_face pose top_pose dimensions confidence
                               point_count source_level stamp_s slot_group track_id
                               image_bbox stack_index flip residual */ bool graspable() const; };
struct TowerObservation   { /* slot state height_m top_edge_m footprint_m verticality_deg
                               verticality_valid top_face layers layer_centers confidence
                               source_level stamp_s residual */ TeamColor is_whole_tower_of() const; };
struct PerceptionSnapshot { double stamp_s; std::vector<PieceObservation> pieces;
                            std::vector<TowerObservation> towers; std::vector<VisionEvent> events;
                            std::vector<SlotRecord> world; std::vector<std::string> diagnostics;
                            const PieceObservation * piece(const std::string &) const;
                            const TowerObservation * tower(const std::string &) const;
                            std::vector<const PieceObservation *> graspable() const; };
struct SlotRecord         { std::string group, slot_id, state; double confidence, stamp_s;
                            SourceLevel source_level; double ttl_s; std::string detail;
                            double age_s() const; TruthValue freshness(double now_s) const;
                            bool expired(double now_s) const; SlotRecord at(double now_s) const;
                            std::string to_json() const; };
```

**geometry.hpp**（`namespace geometry`）

```cpp
using Point2D = std::array<double,2>;
inline constexpr unsigned int DEFAULT_SEED = 20261109U;
std::vector<Point2D> convex_hull_2d(const std::vector<Point2D> &);
struct MinAreaRect { Point2D center; double length, width, yaw, area;
                     double long_edge() const; double short_edge() const; };
MinAreaRect minimum_area_rect(const std::vector<Point2D> &);

struct Plane { Vec3 normal; double offset; double distance(Vec3) const; Vec3 project(Vec3) const;
               Plane flip() const; };
std::pair<Plane,double> fit_plane_pca(const std::vector<Vec3> &);
struct PlaneFit { std::optional<Plane> plane; std::vector<std::uint8_t> inliers; double rms; };
PlaneFit fit_plane_ransac(const std::vector<Vec3> & points, double distance_threshold,
                          int max_iterations = 120, std::optional<Vec3> normal_hint = std::nullopt,
                          double max_angle_deg = 25.0, double min_inlier_ratio = 0.15,
                          unsigned int seed = DEFAULT_SEED);

struct Circle2D { Vec3 center; double radius, rms; };
std::optional<Circle2D> fit_circle_2d(const std::vector<Vec3> &);
struct CircleFit { std::optional<Circle2D> circle; std::vector<std::uint8_t> inliers; };
CircleFit fit_circle_ransac(const std::vector<Vec3> & points, double radius_prior,
                            double radius_tolerance, double distance_threshold,
                            int max_iterations = 200, double min_inlier_ratio = 0.30,
                            unsigned int seed = DEFAULT_SEED);

struct Sphere { Vec3 center; double radius, inlier_ratio, rms; };
struct SphereSolution { Vec3 center; double radius, rms; };
std::optional<SphereSolution> fit_sphere_lsq(const std::vector<Vec3> &);
struct SphereFit { std::optional<Sphere> sphere; std::vector<std::uint8_t> inliers; };
SphereFit fit_sphere_ransac(const std::vector<Vec3> & points, double radius_prior,
                            double radius_tolerance, int max_iterations = 200,
                            double min_inlier_ratio = 0.60, unsigned int seed = DEFAULT_SEED);

struct Line3D { Vec3 point, direction; };
Line3D fit_line_3d(const std::vector<Vec3> &);
double verticality_deg(const std::vector<Vec3> &);
Vec3 rotate_about_axis(const Vec3 & vector, const Vec3 & axis, double angle_deg);
std::vector<Vec3> voxel_downsample(const std::vector<Vec3> & points, double size);

void symmetric_eigen_3x3(const Matrix3 & m, std::array<double,3> * values, Matrix3 * vectors);
Matrix3 nearest_rotation(const Matrix3 & m);
double determinant(const Matrix3 & m);
```

**color.hpp**（`namespace color`）

```cpp
using Rgb = std::array<int,3>;
inline constexpr double REFERENCE_DISTANCE_MAX = 0.20;
inline constexpr double REFERENCE_SEPARATION_MIN = 0.05;
struct Chromaticity { double r, g, b; static std::optional<Chromaticity> from_rgb(const Rgb &);
                      double distance(const Chromaticity &) const; };
struct FaceColorStat { UpFace up_face; double red_ratio, blue_ratio, coverage;
                       int sample_pixels; double confidence; bool is_pure() const; };
struct ColorModelOptions { int min_sum; double red_r_min, red_r_minus_g_min, blue_b_min,
                           blue_b_minus_r_min, pure_dominance, mixed_low, mixed_high,
                           min_coverage; int min_samples; };
class ChromaticityColorModel {
  explicit ChromaticityColorModel(const ColorModelOptions & = {});
  const ColorModelOptions & options() const;
  TeamColor classify(const Rgb &) const;
  std::pair<TeamColor,double> color_ratio(const Rgb &) const;
  std::vector<std::int8_t> classify_array(const std::vector<Rgb> &) const;   // 0/1/2
  FaceColorStat classify_face(const std::vector<Rgb> &) const;
  bool calibrate_from_faces(const std::vector<Rgb> & red, const std::vector<Rgb> & blue);
  bool has_reference() const;
  std::optional<Chromaticity> red_reference() const, blue_reference() const;
};
Chromaticity mean_chromaticity(const std::vector<Chromaticity> &);
```

**config.hpp**（`namespace config`）

```cpp
class ConfigError        : public std::runtime_error;   // 对应 Python ValueError
class ConfigFileNotFound : public std::runtime_error;   // 对应 Python FileNotFoundError
std::string resolve_config_path(const std::optional<std::string> & explicit_path = std::nullopt);

struct CameraChannelConfig; struct FaceColorThresholds; struct ChromaticityThresholds;
struct CameraConfigSet;     struct GroundFilterConfig;  struct PointCloudConfig;
struct BoxOperatorConfig;   struct TopOperatorConfig;   struct SlotOperatorConfig;
struct HoleOperatorConfig;  struct BallOperatorConfig;  struct TagOperatorConfig;
struct TransferOperatorConfig; struct OperatorsConfig;
using OperatorConfig = std::variant<BoxOperatorConfig, TopOperatorConfig, SlotOperatorConfig,
                                    HoleOperatorConfig, BallOperatorConfig, TagOperatorConfig,
                                    TransferOperatorConfig>;
struct ViewPlannerConfig; struct BudgetConfig; struct PedestalConfig;
struct TrackingConfig;    struct EventConfig;  struct Extrinsic;

struct VisionConfig {
  YAML::Node raw;
  std::string base_frame, head_frame, wrist_frame;
  Extrinsic head_to_base;
  CameraConfigSet cameras; PointCloudConfig point_cloud; OperatorsConfig operators;
  ViewPlannerConfig view;  BudgetConfig budget;
  std::vector<TowerSlot> towers; std::vector<PedestalConfig> pedestals;
  std::map<std::string, std::vector<std::string>> world_slots;
  TrackingConfig tracking; EventConfig events;
  double static_before_measurement_s, pose_max_age_s;
  std::map<std::string,double> ttls;
  TeamColor team = TeamColor::RED;

  static VisionConfig from_yaml(const std::optional<std::string> & path = std::nullopt,
                                TeamColor team = TeamColor::RED);
  void validate() const;
  const PedestalConfig & pedestal(const std::string &) const;   // 未配置抛 std::out_of_range
  const TowerSlot & tower(const std::string &) const;
  OperatorConfig operator_config(const std::string &) const;    // "box"…"transfer"
  double layer_height(LayerRole) const;
};
```

**world_state.hpp**

```cpp
class WorldStateTable {
  bool update(const SlotRecord &);                         // 拒绝倒灌，返回是否写入
  int  update_many(const std::vector<SlotRecord> &);
  SlotRecord get(const std::string & group, const std::string & slot_id, double now_s) const;
  SlotRecord get(SlotGroup group, const std::string & slot_id, double now_s) const;
  std::vector<SlotRecord> snapshot(double now_s,
      const std::optional<std::string> & group = std::nullopt) const;
  std::vector<SlotRecord> snapshot(double now_s, SlotGroup group) const;
  std::map<std::string,std::string> states(const std::string & group, double now_s) const;
  std::map<std::string,std::string> states(SlotGroup group, double now_s) const;
  void register_slots(const std::string & group, const std::vector<std::string> &, double ttl_s);
  void register_slots(SlotGroup group, const std::vector<std::string> &, double ttl_s);
  std::size_t size() const;  long long writes() const;
  std::vector<SlotRecord> records() const;                 // 对应 Python 的 __iter__
  int prune(double now_s, double keep_unknown_s = 60.0);
};
```

**tf.hpp**（`namespace tf`）

```cpp
class FrameMismatch : public std::runtime_error;
class FrameGraphError : public std::runtime_error;
struct Transform { Vec3 translation; Matrix3 rotation;
  static Transform from_rpy(const Vec3 &, double roll, double pitch, double yaw);
  static Transform identity();
  static Transform from_quaternion(const Vec3 &, double x, double y, double z, double w);
  Vec3 apply(const Vec3 &) const;  std::vector<Vec3> apply_array(const std::vector<Vec3> &) const;
  Vec3 apply_direction(const Vec3 &) const;  Transform compose(const Transform &) const;
  Transform inverse() const;  std::array<double,4> to_quaternion() const;  Matrix4 to_matrix() const; };
class FrameGraph { void broadcast(const std::string & parent, const std::string & child,
                                 const Transform & parent_from_child);
                   Transform lookup(const std::string & target, const std::string & source) const;
                   bool known(const std::string &) const;
                   Pose3 transform_pose(const Pose3 &, const std::string & target_frame) const; };
std::array<double,3> rpy_from_matrix(const Matrix3 &);
void require_frame(const std::string & actual, const std::string & expected,
                   const std::string & what);   // 不一致抛 FrameMismatch
```

**terminal.hpp**（`namespace terminal`）

```cpp
struct Palette;                                  // ANSI 常量
struct StartupCheck { std::string name, state, detail; };   // state: "ok" | "pending" | "warn"
struct StartupInputs { bool config_ok; std::string backend; int slot_count;
                       bool depth_ready, odom_ready, tf_map_ready; std::string team; };
std::vector<StartupCheck> startup_checks(const StartupInputs &);
class TerminalDashboard {
  explicit TerminalDashboard(bool use_color = true);
  std::string banner() const;  std::string snapshot(const PerceptionSnapshot &) const;
  std::string rules_summary() const;  void print_banner() const;
  void play_startup(const std::vector<StartupCheck> & = {}, bool animate = true,
                    double sweep_seconds = 0.55, double line_seconds = 0.10, int width = 62) const;
};
```

**calibration.hpp**（`namespace calibration`）

```cpp
struct IntrinsicsResult  { fx fy cx cy width height dist rms_px n_views;
                           bool ok() const; std::string to_yaml_fragment() const;
                           std::string compare_with_reported(fx, cx, cy) const; };
std::pair<bool,std::string> check_intrinsics_sane(double fx, double fy, int width, int height);

struct ExtrinsicsResult  { Vec3 translation; double roll, pitch, yaw, rms_m; int n_samples;
                           double rotation_spread_deg;
                           bool ok() const; Pose3 as_pose() const; std::string to_yaml_fragment() const;
                           std::string height_check(std::optional<double> expected_z = std::nullopt) const; };
ExtrinsicsResult solve_camera_to_base(const std::vector<Pose3> & board_poses_in_camera,
                                      std::optional<Pose3> board_pose_in_base = std::nullopt);
double rotation_angle_between(const Matrix3 & left, const Matrix3 & right);
Vec3   rotation_inverse_apply(const Matrix3 & rotation, const Vec3 & vector);

struct ChromaticitySuggestion { /* *_min 阈值 + 样本数 + separation; ok(); to_yaml_fragment() */ };
struct ConfusionReport        { /* recall / background_false_rate / report() */ };
ChromaticitySuggestion suggest_chromaticity(const std::vector<color::Rgb> & red_pixels,
                                            const std::vector<color::Rgb> & blue_pixels,
                                            double margin = 0.02, double percentile = 5.0);
ConfusionReport evaluate_thresholds(const ChromaticitySuggestion & thresholds,
                                    const std::vector<color::Rgb> & red_pixels,
                                    const std::vector<color::Rgb> & blue_pixels,
                                    const std::vector<color::Rgb> & background_pixels = {},
                                    int min_sum = 60);
struct FaceDominance { std::vector<double> red_ratios, blue_ratios; double margin_red, mid; };
FaceDominance face_dominance_samples(const std::vector<std::vector<color::Rgb>> & pixels_by_face);
Pose3 board_pose_from_rvec_tvec(const std::array<double,3> & rvec, const Vec3 & tvec);
struct Dispersion { double mean, std, min, max; };
Dispersion summarize_dispersion(const std::vector<double> & values);
double diagonal_of_intrinsics(double fx, double fy);
```

## 5. 编译与测试

```bash
cd /data/workspace/nvwa_vision
source /opt/ros/humble/setup.bash

# 换过实现/改过头文件时**先删本包的构建产物**，否则可能拿到上一版的可执行文件：
rm -rf build/nvwa_facts install/nvwa_facts

colcon build --packages-select nvwa_facts --cmake-args -DBUILD_TESTING=ON
colcon test  --packages-select nvwa_facts
colcon test-result --test-result-base build/nvwa_facts
# 期望：99 tests, 0 errors, 0 failures, 0 skipped
```

### 5.1 测试计数怎么读（别被 `test-result` 的默认范围误导）

| 统计口径 | 数值 | 组成 |
|---|---|---|
| `colcon test-result --test-result-base build/nvwa_facts` | **99** | 93 个 gtest 用例 + 6 个 CTest 条目（每个测试二进制算 1 条） |
| 不加 `--test-result-base`（工作区全量） | 151+ | 会**叠加其它包**遗留在各自 `build/<pkg>/test_results` 里的旧结果 |
| gtest 用例本身 | **93** | rules 16 + geometry 16 + color 14 + config 15 + world_state 11 + calibration 21 |

所以"99 tests / 0 failures"是本包的正确验收读数；出现 `10 failures` 这类数字时，
失败条目会同时出现在 gtest 用例和对应的 CTest 条目上（例如 7 个用例失败 + 3 个二进制失败 = 10）。

编译选项固定为 `-Wall -Wextra -Wpedantic`，**要求零 warning**（本包是判据的唯一来源，
一处隐式转换就够让"UNKNOWN 当 FALSE"这类 bug 静默通过）。

单独跑某个测试：

```bash
./build/nvwa_facts/test_rules --gtest_filter='RulesTest.*'
./build/nvwa_facts/test_config --gtest_filter='*Validation*'
```

不装 ROS 也能自己编译（本包唯一的链接依赖是 yaml-cpp）：

```bash
g++ -std=c++17 -Wall -Wextra -Wpedantic \
    -Iinstall/nvwa_facts/include \
    your.cpp install/nvwa_facts/lib/libnvwa_facts.a -lyaml-cpp
```

## 6. 四个容易写错、这里已经钉住的地方

### 6.1 `UNKNOWN` 不能被隐式当真/假

```cpp
enum class TruthValue { TRUE, FALSE, UNKNOWN };
bool to_bool(TruthValue) = delete;          // 连"显式转一下"这条捷径也堵住
```

`enum class` 本身没有到 `bool` 的隐式转换，`if (truth)` 编译不过；被删除的 `to_bool()`
再挡掉"那我显式转一下"。唯一允许的写法是

```cpp
if (value == TruthValue::TRUE)     { ... }
else if (value == TruthValue::UNKNOWN) { /* 重测，而不是"当作不存在" */ }
```

把"没看清"当"不存在"是最高频的静默 bug。C++ 语法层面无法阻断 `static_cast<bool>(value)`，
只能靠这条约定与 code review —— 单测里也钉住了三值互不相等（`test_rules.cpp`）。

### 6.2 层心距是 `(0.350, 0.275)`，不是 `(0.350, 0.350)`

```cpp
rules::TOWER.center_spacings_m();   // {0.350, 0.275}
```

第三层是 200 mm 的塔顶，中心距 = (350+200)/2 = **275 mm**。写成 350 会让**每一座搭好的
三层塔都被判失败**（残差 75 mm）。

### 6.3 塔顶初态是「某一侧面向上」，不是「红顶朝上」

```cpp
rules::TOP_ORIENTATION.initial_face_up;   // "MIXED"
```

4.1.4 原文：裁判摆放时"每个塔顶的某一侧面向上"。配合术语 13（4 侧半红半蓝、2 顶一红一蓝
且互为对面）可推出：**开赛时棋盘上不存在纯色顶面朝上的件**，**必须翻转**才能封顶，
且**任意一件都能翻成任一种颜色**（所以"挑一件红面朝上的"这种策略不存在）。
翻转方案的旋转轴符号必须回代自检（`geometry::rotate_about_axis` 的注释与单测）。

### 6.4 保护法则是五色石的**资格**，不是可选加分项

```cpp
rules::PROTECTION;   // towers_required=2, public_required=1
```

3.6.1：先建成 >=2 座本队全塔、其中 >=1 座在 L1 公共建塔处或 L2，**才有资格**取五色石。
所以"1 座塔 + 五色石"在规则上不成立。

## 7. 与 Python 版的差异

本节逐条列出与已删除的 `nvwa_facts/*.py` 的行为/接口差异，以及**按正确实现修正**
的地方。凡是"判据/数值/语义"没有变化的部分，这里不列。

### 7.1 接口层（不可避免的映射差异）

1. **构建系统**：`ament_python` -> `ament_cmake`。`from nvwa_facts import rules` ->
   `#include "nvwa_facts/rules.hpp"` + 链接库。
2. **命名**：类 `PascalCase`、函数与成员 `snake_case`、常量 `UPPER_SNAKE`。Python 的
   `@property` 改成无参 `const` 成员函数（`TOWER.total_height_m()`）。
3. **枚举**：`enum class`；`TeamColor` / `PieceKind` / `SourceLevel` 的**数值与 `IntEnum`
   完全相同**（要写进消息字段）。Python 的 `.name` / `.value` 属性改成自由函数
   `to_string()`（C++ 的 `enum` 不能有成员函数），字符串逐字一致。
4. **容器与返回值**：Python 的 `tuple` / `list[Vec3]` / `tuple[Plane, mask, rms]` 改成
   `std::array` / `std::vector` / 具名结构体（`PlaneFit` / `CircleFit` / `SphereFit` /
   `SphereSolution` / `Line3D` / `MinAreaRect`）。"元组第几个是什么"这种暗约定不再存在。
5. **`None`** -> `std::optional`（`pixel_of`、`fit_circle_2d`、`flip`、`image_bbox`…）或
   `nullptr`（`PerceptionSnapshot::piece/tower` 返回指针，让"找不到"与"找到一件空件"
   在类型上可分）。
6. **异常**：`ValueError` -> `config::ConfigError`；`FileNotFoundError` ->
   `config::ConfigFileNotFound`；`KeyError`（`pedestal` / `tower` / `operator_config`）->
   `std::out_of_range`；`FrameMismatch` 保留为同名异常类；TF 不连通新增
   `tf::FrameGraphError`（Python 是 `KeyError`）。
7. **`SlotRecord` 的定义位置**：移到 `types.hpp`（`PerceptionSnapshot::world` 按值持有它，
   放在 `world_state` 层会形成循环依赖）。`#include "world_state.hpp"` 依然能拿到
   `SlotRecord`，用法不变。
8. **`WorldStateTable::register` -> `register_slots`**：`register` 是 C++ 保留字。
9. **`VisionConfig::raw`** 是 `YAML::Node`（不是 `dict`）；`cameras.chromaticity` 由未类型化
   `dict` 改成 `ChromaticityThresholds`（5 个字段，名字与 vision.yaml 一一对应），
   原始节点仍可从 `raw` 取到。
10. **`operator_config(name)`** 返回 `std::variant<...>`（Python 返回 `Any`）。
11. **`VisionEvent::to_dict()` -> `to_json()`**：直接返回一行 JSON（数字保留位数与 Python 的
    `round()` 显示一致），不引入 JSON 库；`SlotRecord` 同样提供 `to_json()`。
12. **`startup_checks`** 用 `StartupInputs` 结构体代替 Python 的关键字参数。
13. **向量化接口合并**：迁移前 Python 有"逐像素 `classify`"与"numpy `classify_array`"两套实现
    （曾靠 Python 对拍用例守住）。C++ 只有一个实现，`classify_array` 内部就是逐像素
    调用 `classify` —— 语义相同，且不再有"两套判据不同步"的风险。
    `ImageFrame::pixel_region` 由生成器返回 `std::vector`。
14. **配置路径第 3 级**不再用 `ament_index_python.get_package_share_directory`，而是直接遍历
    `AMENT_PREFIX_PATH` 找 `share/nvwa_br_bringup/config/vision.yaml` —— 为了让本包保持
    "零 ROS 依赖"（不引入 `ament_index_cpp`）。四级回退顺序与语义不变。
15. **终端面板**：着色时的列对齐按**可见宽度**补齐。Python 把 ANSI 转义序列也算进
    `f"{text:<28}"` 的宽度，开颜色时列会错位。这是渲染修正，不影响任何判定。

### 7.2 按正确实现修正的行为（Python 版有隐患）

1. **`ViewRequirement::observable` 对 NaN 视角弃权**。
   Python 只把 `None` 当"没测出"，而 `NaN` 与任何数比较都是 `False`，于是
   `NaN > max_view_angle_deg` 与 `NaN < min_view_angle_deg` 都不成立，所有视角门限被**静默跳过**
   并返回 `TRUE`。上游算 `arccos`/`atan2` 退化时正好会给 NaN，这会变成"视角检查形同虚设"。
   C++ 版把"非有限值"一律按"没测出"处理，返回 `UNKNOWN`。
2. **`fit_plane_pca` 点数 < 3 时返回哨兵（`rms = inf`）而不是任意平面**。
   Python 版对一个秩亏的 `(1..2, 3)` 矩阵做 SVD，`vh[-1]` 落在零空间里，方向**不唯一**：它返回
   一个"过这两点但朝向任意"的平面，而残差还可能很小，算子于是把它当合法平面用。
   C++ 版显式返回 `rms = inf` 的退化平面，让残差门限自然失败 -> `UNKNOWN`
   （"不可观测就给 UNKNOWN，绝不猜"）。
3. **`fit_circle_2d` / `fit_sphere_lsq` 退化返回空的 `std::optional`**。
   Python 版对奇异法方程调 `np.linalg.lstsq` **不会报错**，而是给出最小范数解 —— 一个把圆心
   送到几米外的"圆"，同样被当成合法解。C++ 版在主元 < 1e-14 时直接返回空，把"退化"变成
   类型上必须处理的分支。
4. **`rotate_about_axis` 对零轴返回原向量**。Python 版零轴单位化后得到零向量，
   `k.cross(v)` 为 0，结果退化成 `v*cos(theta)` —— 一个**看起来像旋转结果**的错误值。
   C++ 版显式判退化并原样返回，同时在单测里钉住"轴符号"这条判据。
5. **`VoxelDownsample` 保序**：体素顺序按**首次出现**顺序输出。Python 依赖 `dict` 的插入顺序，
   C++ 用 `std::map` 索引 + 插入序数组实现同样的语义（`std::unordered_map` 会破坏这一点）。
6. **`fixed` 类格式化**：`terminal` 与 JSON 的数字格式分别按"固定小数位"与"去尾随 0"实现，
   与 Python 的 `f"{x:.2f}"` / `repr(round(x, n))` 两套显示习惯对齐。

### 7.3 已知差异（无法或无意消除）

1. **RANSAC 的随机序列**：C++ 用 `std::mt19937`（种子同样是 `DEFAULT_SEED = 20261109`），
   与 Python 的 `random.Random` **不是同一条序列**。因此同一份 bag 在两侧各自可复现，
   但**抽到的三点**不保证相同，内点掩码的细节可能不同。统计结论（是否收敛、参数是否在门限内）
   一致。单测只断言几何结论，不断言具体内点下标。
2. **`static_cast<bool>(TruthValue)` 无法在语法层阻断**（`enum class` 已阻断隐式转换，
   `to_bool` 已删除）。Python 版是运行期抛 `TypeError`。三维语义本身由
   `enum class` + 三值比较保证；禁止强转是 code review 级约束，见 §6.1。
3. **`age_s()` 仍恒为 0**（与 Python 一致）：真正的年龄必须由调用方传 `now`
   （`freshness` / `expired` / `at`）。保留它只是为了接口一一对应。

## 8. 依赖

| 类型 | 依赖 | 说明 |
|---|---|---|
| 构建 | `ament_cmake`、C++17 编译器 | CMake >= 3.8 |
| 运行 | `yaml-cpp`（0.7 已装） | 唯一的运行期依赖：解析 vision.yaml |
| 测试 | `ament_cmake_gtest` | 6 个 gtest 目标 |

**不依赖** `rclcpp` / `rclpy` / `ament_index_cpp` / `sensor_msgs` / `cv_bridge` / Eigen / PCL。
三维向量、3x3 特征分解（Jacobi）、SVD 投影（极分解）与 Rodrigues 都是本包自己实现的。

## 9. 与其它包的关系（迁移提醒）

* 其它移植包原先 `import nvwa_facts`，现在必须改为
  `find_package(nvwa_facts REQUIRED)` + 链接库（`package.xml` 里加
  `<depend>nvwa_facts</depend>`）。
* 原根目录 Python `tests/` 已删除；规则/标定断言已全部搬到本包的
  `test/test_rules.cpp` 与 `test/test_calibration.cpp`（含"不可回退"的断言），统一由
  `./run_tests.sh` 执行。
* 配置文件仍是 `src/action/bringup/nvwa_br_bringup/config/vision.yaml`，
  键名、单位（米/弧度/秒）与默认值**完全不变**；`resolve_config_path()` 找的就是同一份文件。
