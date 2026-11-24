#include "nvwa_br_perception_core/view.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <set>
#include <stdexcept>
#include "nvwa_facts/rules.hpp"
namespace nvwa::perception
{
  namespace
  {
    constexpr double kPi = 3.14159265358979323846;
    double radians(double degrees)
    {
      return degrees * kPi / 180.0;
    }
    double degrees(double radian)
    {
      return radian * 180.0 / kPi;
    }
    std::string format_fixed(double value, int decimals)
    {
      char buffer[64];
      std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
      return std::string(buffer);
    }
    double weight_of(
        const std::map<std::string, double> &defaults, const std::map<std::string, double> &overrides,
        const std::string &key)
    {
      const auto override_entry = overrides.find(key);
      if (override_entry != overrides.end())
      {
        return override_entry->second;
      }
      const auto default_entry = defaults.find(key);
      if (default_entry != defaults.end())
      {
        return default_entry->second;
      }
      return 1.0;
    }

  } // namespace
  // ---------------------------------------------------------------------------
  // ObservabilityDomain
  // ---------------------------------------------------------------------------
  std::optional<double> ObservabilityDomain::gamma_for(
      double camera_height_m, double target_height_m, double horizontal_m) const
  {
    const double rise = camera_height_m - target_height_m;
    if (requires_above && rise <= 0.02)
    {
      return std::nullopt;
    }
    if (horizontal_m <= 1e-6)
    {
      // 正上方：没有水平距离时 γ=90°（若相机确实更高）；否则无解。
      return rise > 0.0 ? std::optional<double>(0.0) : std::nullopt;
    }
    return degrees(std::atan2(std::fabs(rise), horizontal_m));
  }
  namespace
  {
    constexpr double kBallMaxViewAngleDeg = 70.0;
    constexpr double kTransferMaxViewAngleDeg = 62.0;
    constexpr int kTopMinPixels = 1200;
    constexpr int kSlotMinPixels = 2000;
    constexpr int kHoleMinPixels = 900;
    constexpr int kBallMinPixels = 1200;
    constexpr int kTransferMinPixels = 2000;

  } // namespace

  std::map<std::string, ObservabilityDomain> domains_from_operator_config(
      const common::config::OperatorsConfig &operators)
  {
    // **单一真值来源**：γ 的上下限与像素门限一律从算子自己的配置派生。
    // 这里不允许再手写 15/55/60/25 之类的数 —— 那会立刻产生"规划器按一套、算子按另一套"
    // 的分裂：规划器推荐 γ=65°，O_slot 判 VIEW_UNSATISFIED，机器人被指到一个
    // 永远测不出结果的位置，日志里两侧都"没有报错"。
    //
    // 尺寸类字段（target_size_m）一律来自 rules::（术语 11/13/14/20），也不另写常数。
    const double heavy_edge = common::rules::FOUNDATION.max_edge_m();
    const double top_edge = common::rules::TOP.max_edge_m();
    const double stone_diameter = common::rules::STONE_DIAMETER_M;
    const double hole_diameter = 2.0 * common::rules::FIELD.central_base_hole_radius_m();
    const double build_zone_edge = common::rules::FIELD.build_zone_edge_m;

    std::map<std::string, ObservabilityDomain> domains;
    // O_box：顶面 350，需要俯视（requires_above），γ 上限来自 box.max_view_angle_deg。
    domains["box"] = ObservabilityDomain{
        "O_box", 0.0, operators.box.max_view_angle_deg, 0.60, 1.40, operators.box.min_top_pixels,
        heavy_edge, true, "head"};
    // O_top：必须斜视 —— 下限来自 top.min_view_angle_deg（这是本算子独有的约束）。
    domains["top"] = ObservabilityDomain{
        "O_top", operators.top.min_view_angle_deg, operators.top.max_view_angle_deg, 0.25, 1.20,
        kTopMinPixels, top_edge, true, "wrist"};
    // O_slot：看轮廓即可，不需要看顶面；上限来自 slot.max_view_angle_deg。
    domains["slot"] = ObservabilityDomain{
        "O_slot", 0.0, operators.slot.max_view_angle_deg, 1.00, 4.00, kSlotMinPixels, build_zone_edge,
        false, "head"};
    // O_hole：座孔深 100 mm，必须近垂直俯视；上限来自 hole.max_view_angle_deg。
    domains["hole"] = ObservabilityDomain{
        "O_hole", 0.0, operators.hole.max_view_angle_deg, 0.30, 0.60, kHoleMinPixels, hole_diameter,
        true, "wrist"};
    // O_ball / O_transfer 没有视角配置项，用上面两个具名常量作唯一来源。
    domains["ball"] = ObservabilityDomain{
        "O_ball", 0.0, kBallMaxViewAngleDeg, 0.50, 1.50, kBallMinPixels, stone_diameter, false,
        "wrist"};
    domains["transfer"] = ObservabilityDomain{
        "O_transfer", 0.0, kTransferMaxViewAngleDeg, 0.50, 1.30, kTransferMinPixels, heavy_edge, true,
        "head"};
    return domains;
  }

  std::map<std::string, ObservabilityDomain> default_domains()
  {
    // 与上述派生函数**同一份逻辑**，喂的是"配置结构体的默认值"。
    // 这样"默认域"与"从 vision.yaml 派生的域"永远只可能因为 vision.yaml 的取值不同而不同，
    // 不会因为有人手改了一份常数表而悄悄分叉。
    return domains_from_operator_config(common::config::OperatorsConfig{});
  }

  // ---------------------------------------------------------------------------
  // SphereReachModel
  // ---------------------------------------------------------------------------
  SphereReachModel::SphereReachModel(
      double shoulder_height_m, double shoulder_forward_m, double reach_m, double min_height_m,
      double max_height_m)
      : shoulder_height_m_(shoulder_height_m),
        shoulder_forward_m_(shoulder_forward_m),
        reach_m_(reach_m),
        min_height_m_(min_height_m),
        max_height_m_(max_height_m)
  {
  }

  bool SphereReachModel::can_reach(const common::Vec3 &camera_position) const
  {
    if (camera_position.z < min_height_m_ || camera_position.z > max_height_m_)
    {
      return false;
    }
    const common::Vec3 shoulder{shoulder_forward_m_, 0.0, shoulder_height_m_};
    return (camera_position - shoulder).norm() <= reach_m_;
  }

  double SphereReachModel::shoulder_height_m() const
  {
    return shoulder_height_m_;
  }

  double SphereReachModel::shoulder_forward_m() const
  {
    return shoulder_forward_m_;
  }

  double SphereReachModel::reach_m() const
  {
    return reach_m_;
  }

  // ---------------------------------------------------------------------------
  // 遮挡
  // ---------------------------------------------------------------------------
  CylinderObstacle CylinderObstacle::for_tower(
      const common::Vec3 &center, double base_z_m, double height_m, const std::string &label)
  {
    // 500×500 建塔处的半对角线 = 0.5 * sqrt(2) / 2 = 0.354。用外接圆而不是内切圆：
    // 宁可多绕一步，也不要因为"擦着角过去"而撞塔（3.5.5 是重罚）。
    const double half_diagonal = common::rules::FIELD.build_zone_edge_m * std::sqrt(2.0) / 2.0;
    CylinderObstacle obstacle;
    obstacle.center = common::Vec3{center.x, center.y, base_z_m};
    obstacle.radius_m = half_diagonal;
    obstacle.height_m = height_m;
    obstacle.label = label;
    return obstacle;
  }

  bool segment_hits_cylinder(
      const common::Vec3 &origin, const common::Vec3 &target, const CylinderObstacle &obstacle,
      double clearance_m)
  {
    const double dx = target.x - origin.x;
    const double dy = target.y - origin.y;
    const double fx = origin.x - obstacle.center.x;
    const double fy = origin.y - obstacle.center.y;
    const double radius = obstacle.radius_m + clearance_m;

    const double a = dx * dx + dy * dy;
    if (a < 1e-12)
    {
      // 退化：相机与目标在同一竖直线上。此时只要水平距离落在圆柱内就算被挡。
      return std::hypot(fx, fy) <= radius;
    }
    const double b = 2.0 * (fx * dx + fy * dy);
    const double c = fx * fx + fy * fy - radius * radius;
    const double discriminant = b * b - 4.0 * a * c;
    if (discriminant < 0.0)
    {
      return false; // 水平面上不相交
    }

    const double root = std::sqrt(discriminant);
    const std::array<double, 2> parameters{{(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)}};
    for (const double t : parameters)
    {
      if (t >= 0.0 && t <= 1.0)
      {
        const double z = origin.z + t * (target.z - origin.z);
        if (z >= obstacle.center.z && z <= obstacle.center.z + obstacle.height_m)
        {
          return true;
        }
      }
    }
    return false;
  }

  // ---------------------------------------------------------------------------
  // ViewGoal
  // ---------------------------------------------------------------------------
  std::string ViewGoal::to_json() const
  {
    // 角度转度、位置保留 4 位（米）：对外 JSON 才做单位/精度归一，内部一律米/弧度。
    return "{\"operator\":\"" + operator_name + "\",\"camera\":\"" + camera + "\",\"base\":{\"x\":" +
           format_fixed(base_position.x, 4) + ",\"y\":" + format_fixed(base_position.y, 4) +
           ",\"z\":" + format_fixed(base_position.z, 4) + "},\"base_yaw_deg\":" +
           format_fixed(degrees(base_yaw_rad), 2) + ",\"distance_m\":" + format_fixed(distance_m, 3) +
           ",\"azimuth_deg\":" + format_fixed(azimuth_deg, 1) + ",\"gamma_deg\":" +
           format_fixed(gamma_deg, 1) + ",\"expected_pixels\":" + std::to_string(expected_pixels) +
           ",\"camera_height_m\":" + format_fixed(camera_height_m, 3) + ",\"score\":" +
           format_fixed(score, 4) + ",\"notes\":\"" + notes + "\"}";
  }

  // ---------------------------------------------------------------------------
  // ViewPlanner
  // ---------------------------------------------------------------------------
  bool ViewPlanner::CheckOutcome::ok() const
  {
    return code == "OK";
  }
  ViewPlanner::ViewPlanner(
      const common::config::ViewPlannerConfig &config, const common::config::OperatorsConfig &operators)
      : config_(config), domains_(domains_from_operator_config(operators))
  {
    camera_heights_["head"] = 1.28;
    camera_heights_["wrist"] = 1.30;
    // 默认权重与 Python 版一致；配置里的 cost_weights 覆盖之。
    weights_ = {{"nav", 1.0}, {"switch", 1.5}, {"uncertainty", 1.0}, {"occlusion", 2.0}, {"arm", 0.5}};
  }
  ViewPlanner ViewPlanner::from_vision_config(const common::config::VisionConfig &config)
  {
    return ViewPlanner(config.view, config.operators);
  }
  const common::config::ViewPlannerConfig &ViewPlanner::config() const
  {
    return config_;
  }
  void ViewPlanner::set_domains(std::map<std::string, ObservabilityDomain> domains)
  {
    domains_ = std::move(domains);
  }
  const std::map<std::string, ObservabilityDomain> &ViewPlanner::domains() const
  {
    return domains_;
  }
  void ViewPlanner::set_camera_heights(std::map<std::string, double> heights)
  {
    for (const auto &entry : heights)
    {
      camera_heights_[entry.first] = entry.second;
    }
  }
  void ViewPlanner::set_intrinsics_fx(double fx)
  {
    intrinsics_fx_ = fx;
  }
  void ViewPlanner::set_head_forward_offset(double offset_m)
  {
    head_forward_offset_m_ = offset_m;
  }
  void ViewPlanner::set_wrist_stand_back(double back_m)
  {
    wrist_stand_back_m_ = back_m;
  }

  std::vector<std::string> ViewPlanner::candidate_cameras(
      const ObservabilityDomain &domain, const common::Vec3 &target) const
  {
    std::vector<std::string> cameras;
    const auto head_entry = camera_heights_.find("head");
    const double head_height = head_entry == camera_heights_.end() ? 1.28 : head_entry->second;
    if (!domain.requires_above || head_height > target.z + 0.05)
    {
      cameras.push_back("head");
    }
    // 腕部可以举臂，所以只要目标是"能被臂送到的高度"就一直保留为候选；
    // 真正的可行性由可达性检查（check 里的 OUT_OF_REACH）裁决。
    cameras.push_back("wrist");
    return cameras;
  }

  std::vector<double> ViewPlanner::candidate_heights(
      const std::string &camera, const common::Vec3 &target) const
  {
    const auto entry = camera_heights_.find(camera);
    const double installed = entry == camera_heights_.end() ? 1.28 : entry->second;
    if (camera == "head")
    {
      return {installed};
    }
    // 三个抬升档：0.10 为"刚好高过目标"的贴地斜视（臂展最省），
    // 0.25/0.45 为"高过目标俯视"（看得更全，但需要更大臂展）。
    // 之所以要有 0.10 这档：把相机举得很高会让"需要的垂直臂展"超过物理上限，
    // 而"略高于目标 + 斜视"往往是唯一可行的解。
    std::vector<double> heights{installed};
    const std::array<double, 3> rises{{0.10, 0.25, 0.45}};
    for (const double rise : rises)
    {
      const double candidate = std::round((target.z + rise) * 1000.0) / 1000.0;
      if (candidate > installed &&
          std::find(heights.begin(), heights.end(), candidate) == heights.end())
      {
        heights.push_back(candidate);
      }
    }
    return heights;
  }

  std::vector<double> ViewPlanner::candidate_radii(
      const ObservabilityDomain &domain, double camera_height_m, const common::Vec3 &target) const
  {
    std::vector<double> candidates = config_.candidate_radii_m;
    const double rise = camera_height_m - target.z;
    if (rise > 0.01)
    {
      const std::array<double, 3> gammas{{domain.min_view_angle_deg + 4.0,
                                          (domain.min_view_angle_deg + domain.max_view_angle_deg) / 2.0,
                                          domain.max_view_angle_deg - 4.0}};
      for (const double gamma : gammas)
      {
        if (gamma <= 0.5)
        {
          continue;
        }
        const double radius = rise / std::tan(radians(gamma));
        if (radius >= domain.min_distance_m && radius <= domain.max_distance_m)
        {
          candidates.push_back(std::round(radius * 10000.0) / 10000.0);
        }
      }
    }
    // 去重 + 升序（set 天然做到，且结果稳定可 diff）。
    std::set<double> unique;
    for (const double value : candidates)
    {
      unique.insert(std::round(value * 10000.0) / 10000.0);
    }
    return std::vector<double>(unique.begin(), unique.end());
  }

  ViewPlanner::CheckOutcome ViewPlanner::check(
      const ObservabilityDomain &domain, const std::string &camera, double camera_height,
      const common::Vec3 &target, double azimuth_deg, double radius_m,
      const std::vector<CylinderObstacle> &obstacles) const
  {
    CheckOutcome outcome;
    const std::optional<double> gamma = domain.gamma_for(camera_height, target.z, radius_m);
    if (!gamma.has_value())
    {
      outcome.code = "CAMERA_BELOW_TARGET";
      outcome.detail = camera + " 相机（" + format_fixed(camera_height, 2) + " m）不高于目标（" +
                       format_fixed(target.z, 2) + " m），顶面不可见";
      return outcome;
    }
    if (*gamma < domain.min_view_angle_deg)
    {
      outcome.code = "TOO_VERTICAL";
      outcome.detail = "γ=" + format_fixed(*gamma, 1) + "° < " +
                       format_fixed(domain.min_view_angle_deg, 0) + "°：太正，看不到竖直面";
      return outcome;
    }
    if (*gamma > domain.max_view_angle_deg)
    {
      outcome.code = "TOO_OBLIQUE";
      outcome.detail = "γ=" + format_fixed(*gamma, 1) + "° > " +
                       format_fixed(domain.max_view_angle_deg, 0) + "°：太斜，面被压扁";
      return outcome;
    }
    if (radius_m < domain.min_distance_m || radius_m > domain.max_distance_m)
    {
      outcome.code = "DISTANCE";
      outcome.detail = "距离 " + format_fixed(radius_m, 2) + " m 超出 [" +
                       format_fixed(domain.min_distance_m, 2) + ", " +
                       format_fixed(domain.max_distance_m, 2) + "]";
      return outcome;
    }

    const double edge_px = intrinsics_fx_ * domain.target_size_m / std::max(radius_m, 1e-6);
    const double pixels = edge_px * edge_px; // 面**积**像素
    const int pixel_count = static_cast<int>(std::min(
        pixels, static_cast<double>(std::numeric_limits<int>::max())));
    if (pixel_count < domain.min_pixels)
    {
      outcome.code = "TOO_FEW_PIXELS";
      outcome.detail = std::to_string(pixel_count) + " px² < " + std::to_string(domain.min_pixels) +
                       " px²：看不清颜色";
      return outcome;
    }

    const common::Vec3 unit{std::cos(radians(azimuth_deg)), std::sin(radians(azimuth_deg)), 0.0};
    const common::Vec3 camera_xy{
        target.x + unit.x * radius_m, target.y + unit.y * radius_m, 0.0};
    const double back = camera == "head" ? head_forward_offset_m_ : wrist_stand_back_m_;
    // 底盘退到相机后方 back 米，给头部外参/手臂伸展留空间。
    const common::Vec3 base_position{
        camera_xy.x + unit.x * back, camera_xy.y + unit.y * back, 0.0};
    const double base_yaw = std::atan2(target.y - base_position.y, target.x - base_position.x);

    // 遮挡：视线（相机 -> 目标）不得穿过已建塔/基座。
    const common::Vec3 camera_world{camera_xy.x, camera_xy.y, camera_height};
    for (const CylinderObstacle &obstacle : obstacles)
    {
      if (segment_hits_cylinder(camera_world, target, obstacle, config_.min_clearance_m))
      {
        outcome.code = "OCCLUDED";
        outcome.detail = "视线被 " + (obstacle.label.empty() ? std::string("障碍") : obstacle.label) +
                         " 挡住";
        return outcome;
      }
    }

    // 可达性（腕部）：把相机位置换到**底盘系**再比工作空间。
    if (camera == "wrist")
    {
      const SphereReachModel model(0.75, 0.15, config_.arm_reach_m);
      const common::Vec3 relative = to_base_frame(camera_world, base_position, base_yaw);
      if (!model.can_reach(relative))
      {
        const common::Vec3 shoulder{model.shoulder_forward_m(), 0.0, model.shoulder_height_m()};
        const double need = (relative - shoulder).norm();
        outcome.code = "OUT_OF_REACH";
        outcome.detail = "举到 " + format_fixed(camera_height, 2) + " m 时臂展不足：需要 " +
                         format_fixed(need, 2) + " m > 上限 " +
                         format_fixed(config_.arm_reach_m, 2) + " m（需升降机构或更长臂展）";
        return outcome;
      }
    }
    outcome.code = "OK";
    outcome.base_position = base_position;
    outcome.base_yaw_rad = base_yaw;
    outcome.gamma_deg = *gamma;
    outcome.pixels = pixel_count;
    outcome.camera_world = camera_world;
    return outcome;
  }
  double ViewPlanner::score(
      double radius_m, const std::optional<common::Pose3> &current_base,
      const common::Vec3 &base_position, const std::string &camera) const
  {
    const double nav_weight = weight_of(weights_, config_.cost_weights, "nav");
    const double uncertainty_weight = weight_of(weights_, config_.cost_weights, "uncertainty");
    const double arm_weight = weight_of(weights_, config_.cost_weights, "arm");
    double nav = 0.0;
    if (current_base.has_value())
    {
      nav = std::hypot(
          base_position.x - current_base->position.x, base_position.y - current_base->position.y);
    }
    const double uncertainty = radius_m;
    const double arm = camera == "wrist" ? 0.2 : 0.0;
    return nav_weight * nav + uncertainty_weight * uncertainty + arm_weight * arm;
  }
  std::optional<ViewGoal> ViewPlanner::evaluate(
      const std::string &operator_name, const ObservabilityDomain &domain, const std::string &camera,
      double camera_height, const common::Vec3 &target, double azimuth_deg, double radius_m,
      const std::optional<common::Pose3> &current_base, const std::vector<CylinderObstacle> &obstacles,
      const std::string &last_camera) const
  {
    const CheckOutcome outcome =
        check(domain, camera, camera_height, target, azimuth_deg, radius_m, obstacles);
    if (!outcome.ok())
    {
      return std::nullopt;
    }
    ViewGoal goal;
    goal.operator_name = operator_name;
    goal.camera = camera;
    goal.base_position = outcome.base_position;
    goal.base_yaw_rad = outcome.base_yaw_rad;
    goal.distance_m = radius_m;
    goal.azimuth_deg = azimuth_deg;
    goal.gamma_deg = outcome.gamma_deg;
    goal.expected_pixels = outcome.pixels;
    goal.camera_height_m = camera_height;
    goal.score = score(radius_m, current_base, outcome.base_position, camera);
    const auto wrist_entry = camera_heights_.find("wrist");
    const double wrist_installed = wrist_entry == camera_heights_.end() ? 1.30 : wrist_entry->second;
    std::vector<std::string> notes;
    if (camera == "wrist" && camera_height > wrist_installed + 0.01)
    {
      notes.push_back("需举臂到 " + format_fixed(camera_height, 2) + " m");
    }
    if (!last_camera.empty() && last_camera != camera)
    {
      notes.push_back("换相机");
    }
    for (std::size_t index = 0; index < notes.size(); ++index)
    {
      goal.notes += (index == 0 ? "" : "；") + notes[index];
    }
    return goal;
  }

  std::vector<ViewGoal> ViewPlanner::plan(
      const std::string &operator_name, const common::Vec3 &target,
      const std::optional<common::Pose3> &current_base, const std::vector<CylinderObstacle> &obstacles,
      const std::string &last_camera) const
  {
    const auto domain_entry = domains_.find(operator_name);
    if (domain_entry == domains_.end())
    {
      throw std::out_of_range("未定义可观测域：" + operator_name);
    }
    const ObservabilityDomain &domain = domain_entry->second;

    std::vector<ViewGoal> goals;
    for (const std::string &camera : candidate_cameras(domain, target))
    {
      for (const double camera_height : candidate_heights(camera, target))
      {
        for (const double radius : candidate_radii(domain, camera_height, target))
        {
          for (const double azimuth : config_.candidate_azimuths_deg)
          {
            const std::optional<ViewGoal> goal = evaluate(
                operator_name, domain, camera, camera_height, target, azimuth, radius, current_base,
                obstacles, last_camera);
            if (goal.has_value())
            {
              goals.push_back(*goal);
            }
          }
        }
      }
    }
    std::stable_sort(goals.begin(), goals.end(), [](const ViewGoal &left, const ViewGoal &right)
                     { return left.score < right.score; });
    return goals;
  }
  std::string ViewPlanner::diagnose(
      const std::string &operator_name, const common::Vec3 &target,
      const std::vector<CylinderObstacle> &obstacles) const
  {
    const auto domain_entry = domains_.find(operator_name);
    if (domain_entry == domains_.end())
    {
      throw std::out_of_range("未定义可观测域：" + operator_name);
    }
    const ObservabilityDomain &domain = domain_entry->second;

    std::vector<std::string> reasons;
    for (const std::string &camera : candidate_cameras(domain, target))
    {
      for (const double height : candidate_heights(camera, target))
      {
        for (const double radius : candidate_radii(domain, height, target))
        {
          const CheckOutcome outcome = check(domain, camera, height, target, 0.0, radius, obstacles);
          if (outcome.ok())
          {
            return camera + "@" + format_fixed(height, 2) + " m, L=" + format_fixed(radius, 2) +
                   " m 可行";
          }
          reasons.push_back(
              camera + "@" + format_fixed(height, 2) + " m/L=" + format_fixed(radius, 2) + " m -> " +
              outcome.code + "：" + outcome.detail);
        }
      }
    }
    if (reasons.empty())
    {
      return operator_name + " 无任何候选（检查目标高度 " + format_fixed(target.z, 2) +
             " m 与可观测域配置）";
    }
    // 去重后最多报 6 条，避免刷屏。
    std::vector<std::string> unique;
    for (const std::string &reason : reasons)
    {
      if (std::find(unique.begin(), unique.end(), reason) == unique.end())
      {
        unique.push_back(reason);
      }
    }
    if (unique.size() > 6)
    {
      unique.resize(6);
    }
    std::string text;
    for (std::size_t index = 0; index < unique.size(); ++index)
    {
      text += (index == 0 ? "" : "；") + unique[index];
    }
    return text;
  }

  double ViewPlanner::confidence_target(const std::string &operator_name) const
  {
    const auto entry = config_.confidence_target.find(operator_name);
    if (entry == config_.confidence_target.end())
    {
      return 0.85;
    }
    return entry->second;
  }

  int ViewPlanner::max_attempts() const
  {
    return config_.max_view_attempts;
  }

  common::Vec3 to_base_frame(
      const common::Vec3 &point, const common::Vec3 &base_position, double base_yaw_rad)
  {
    const double dx = point.x - base_position.x;
    const double dy = point.y - base_position.y;
    const double cos_yaw = std::cos(base_yaw_rad);
    const double sin_yaw = std::sin(base_yaw_rad);
    return common::Vec3{
        dx * cos_yaw + dy * sin_yaw, -dx * sin_yaw + dy * cos_yaw, point.z - base_position.z};
  }
} // namespace nvwa::perception
