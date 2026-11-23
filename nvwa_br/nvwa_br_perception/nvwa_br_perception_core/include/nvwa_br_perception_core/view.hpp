// 视角规划器：把"光学条件"翻译成"站哪儿、把臂摆成什么样"。
//
// 要解决的问题
// -----------
// 每个算子都带视角条件（例如"γ≤55°""至少要看见 2 个面"）。如果只把这些条件当作
// "测量失败的原因"，机器人就会原地反复重试。视角规划器的作用是：**在测量之前**就把
// "能满足条件的位置"算出来，让机器人一次站对。
//
// 三条设计判断
// -----------
// 1. **不要"扫一圈找一找"**。180 s 的总预算下，随机扫描的期望代价远高于"算好站位只看一处"。
//    本模块只枚举**有限个候选**（8 个方位 × 若干半径），逐个算代价后取最优。
// 2. **"够不够高"是硬几何条件，不是调参**。目标高度 z_t 高于相机高度 h_c 时，顶面
//    **永远不可见**（视线从下往上）—— 这不是精度问题，是可见性问题。所以本模块直接判定
//    "头部相机不可行 -> 改用腕部相机"，而不是让头部相机去试。
// 3. **"太正也不行"**。塔顶六面分类需要斜视（min_view_angle_deg）；近垂直俯视只能看到
//    朝上的面，判不出翻哪一侧。所以视角有下限，这是 O_top 独有的约束。
//
// 真实世界中必须替换的部分
// ----------------------
// SphereReachModel 现在用的是**解析包络模型**（肩部可达球 + 高度带）。真机上应替换为
// 离线打表的 IK 可达集（实现 ReachabilityModel 即可）。这里给出协议而不是硬编码：
// 宁可显式标出"这是近似"，也不要假装已经知道机械臂能不能到位。
#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

// ---------------------------------------------------------------------------
// 可观测域：每个算子的光学条件
// ---------------------------------------------------------------------------
struct ObservabilityDomain {
  std::string operator_name;
  double min_view_angle_deg = 0.0;
  double max_view_angle_deg = 0.0;
  double min_distance_m = 0.0;
  double max_distance_m = 0.0;
  int min_pixels = 0;
  double target_size_m = 0.0;
  bool requires_above = false;
  std::string preferred_camera = "head";

  std::optional<double> gamma_for(
    double camera_height_m, double target_height_m, double horizontal_m) const;
};

std::map<std::string, ObservabilityDomain> domains_from_operator_config(
  const common::config::OperatorsConfig & operators);

std::map<std::string, ObservabilityDomain> default_domains();

// ---------------------------------------------------------------------------
// 可达性
// ---------------------------------------------------------------------------
class ReachabilityModel
{
public:
  virtual ~ReachabilityModel() = default;
  virtual bool can_reach(const common::Vec3 & camera_position) const = 0;
};

class SphereReachModel : public ReachabilityModel
{
public:
  explicit SphereReachModel(
    double shoulder_height_m = 0.75, double shoulder_forward_m = 0.15, double reach_m = 0.95,
    double min_height_m = 0.05, double max_height_m = 1.95);

  bool can_reach(const common::Vec3 & camera_position) const override;

  double shoulder_height_m() const;
  double shoulder_forward_m() const;
  double reach_m() const;

private:
  double shoulder_height_m_;
  double shoulder_forward_m_;
  double reach_m_;
  double min_height_m_;
  double max_height_m_;
};

// ---------------------------------------------------------------------------
// 遮挡
// ---------------------------------------------------------------------------
struct CylinderObstacle {
  common::Vec3 center;
  double radius_m = 0.0;
  double height_m = 0.0;
  std::string label;

  static CylinderObstacle for_tower(
    const common::Vec3 & center, double base_z_m, double height_m,
    const std::string & label = "tower");
};

bool segment_hits_cylinder(
  const common::Vec3 & origin, const common::Vec3 & target, const CylinderObstacle & obstacle,
  double clearance_m = 0.10);

// ---------------------------------------------------------------------------
// 视角方案
// ---------------------------------------------------------------------------
struct ViewGoal {
  std::string operator_name;
  std::string camera;
  common::Vec3 base_position;
  double base_yaw_rad = 0.0;
  double distance_m = 0.0;
  double azimuth_deg = 0.0;
  double gamma_deg = 0.0;
  int expected_pixels = 0;
  double camera_height_m = 1.28;
  double score = 0.0;
  std::string notes;

  std::string to_json() const;
};

class ViewPlanner
{
public:
  explicit ViewPlanner(
    const common::config::ViewPlannerConfig & config = common::config::ViewPlannerConfig{},
    const common::config::OperatorsConfig & operators = common::config::OperatorsConfig{});

  static ViewPlanner from_vision_config(const common::config::VisionConfig & config);

  const common::config::ViewPlannerConfig & config() const;
  void set_domains(std::map<std::string, ObservabilityDomain> domains);
  const std::map<std::string, ObservabilityDomain> & domains() const;
  void set_camera_heights(std::map<std::string, double> heights);
  void set_intrinsics_fx(double fx);
  void set_head_forward_offset(double offset_m);
  void set_wrist_stand_back(double back_m);

  std::vector<ViewGoal> plan(
    const std::string & operator_name, const common::Vec3 & target,
    const std::optional<common::Pose3> & current_base = std::nullopt,
    const std::vector<CylinderObstacle> & obstacles = {}, const std::string & last_camera = "") const;

  std::string diagnose(
    const std::string & operator_name, const common::Vec3 & target,
    const std::vector<CylinderObstacle> & obstacles = {}) const;

  double confidence_target(const std::string & operator_name) const;

  int max_attempts() const;

private:
  struct CheckOutcome {
    std::string code;
    std::string detail;
    common::Vec3 base_position;
    double base_yaw_rad = 0.0;
    double gamma_deg = 0.0;
    int pixels = 0;
    common::Vec3 camera_world;
    bool ok() const;
  };

  std::vector<std::string> candidate_cameras(
    const ObservabilityDomain & domain, const common::Vec3 & target) const;

  std::vector<double> candidate_heights(const std::string & camera, const common::Vec3 & target) const;

  std::vector<double> candidate_radii(
    const ObservabilityDomain & domain, double camera_height_m, const common::Vec3 & target) const;

  CheckOutcome check(
    const ObservabilityDomain & domain, const std::string & camera, double camera_height,
    const common::Vec3 & target, double azimuth_deg, double radius_m,
    const std::vector<CylinderObstacle> & obstacles) const;

  std::optional<ViewGoal> evaluate(
    const std::string & operator_name, const ObservabilityDomain & domain,
    const std::string & camera, double camera_height, const common::Vec3 & target,
    double azimuth_deg, double radius_m, const std::optional<common::Pose3> & current_base,
    const std::vector<CylinderObstacle> & obstacles, const std::string & last_camera) const;

  double score(
    double radius_m, const std::optional<common::Pose3> & current_base,
    const common::Vec3 & base_position, const std::string & camera) const;

  common::config::ViewPlannerConfig config_;
  std::map<std::string, ObservabilityDomain> domains_;
  std::map<std::string, double> camera_heights_;
  double head_forward_offset_m_ = 0.22;
  double wrist_stand_back_m_ = 0.28;
  double intrinsics_fx_ = 447.0;
  std::map<std::string, double> weights_;
};

common::Vec3 to_base_frame(
  const common::Vec3 & point, const common::Vec3 & base_position, double base_yaw_rad);
}  // namespace nvwa::perception
