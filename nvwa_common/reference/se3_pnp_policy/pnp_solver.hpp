// 8 点 PnP 位姿求解：多解枚举 → 重投影精修 → 深度证伪 → 分级。
//
// 核心原则（从 R8 `docs/keypoint_pose_spec.md` 继承，不许松）：
//   **"数学上能解" ≠ "测量可靠"**。点数不足、深度不 corroborate、对称性无法消解时，
//   必须输出 UNKNOWN，而不是一个"看起来精确"的位姿。下游是按可以失败的测量做决策的，
//   一个错的位姿比没有位姿更糟。
//
// 为什么必须多解：
//   * 共面 4 点有 IPPE 的**镜像二义性**（两个解重投影几乎一样，位姿差了半个塔）；
//   * 脏视角下 EPNP 会掉进局部极小；
//   * 所以这里枚举候选 → 每个都用重投影 GN 精修 → 再用**深度**把二义性分开。
//     重投影误差对"沿光轴整体缩放错位"完全不敏感，只有深度能揭出来。
//
// 与 OpenCV 的关系：OpenCV 提供候选初值（AP3P/IPPE/EPNP/solveP3P），
// 打分、精修、深度证伪、分级全部在本文件里，**不依赖 cv::solvePnPRansac 的黑箱阈值**。
#pragma once

#include <array>
#include <string>
#include <vector>

#include "nvwa_facts/fact.hpp"
#include "nvwa_geometry/camera_model.hpp"
#include "nvwa_geometry/cuboid_model.hpp"
#include "nvwa_geometry/pose_refiner.hpp"

namespace nvwa::geometry
{

enum class PoseStatus {
  kFull,     // 可用于对齐/抓取计算
  kPartial,  // 可用于筛选与粗对齐；不得直接作为闭环终点
  kUnknown,  // 只能用于"知道那里有个方块"；禁止输出纠正量
};

enum class SolveMethod {
  kNone,
  kNonplanarMulti,
  kPlanarIppe,
  kThreePoint,
};

std::string to_string(PoseStatus status);
std::string to_string(SolveMethod method);

struct PoseCandidate {
  Iso3 pose_cam_from_object = Iso3::Identity();
  double rms_px = kNaN;
  double depth_residual_m = kNaN;
  int depth_samples = 0;
  bool depth_ok = false;
};

struct PoseResult {
  PoseStatus status = PoseStatus::kUnknown;
  SolveMethod method = SolveMethod::kNone;

  Iso3 pose_cam_from_object = Iso3::Identity();
  int used_keypoints = 0;
  int candidate_count = 0;

  double rms_px = kNaN;
  double depth_residual_m = kNaN;
  int depth_samples = 0;

  // yaw 定义在相机水平面内：从相机 +X 朝 +Z 量（绕相机"上"轴）。
  // 纯色方块 90° 对称，所以真正有意义的只有 yaw_mod_90_rad。
  double yaw_rad = kNaN;
  double yaw_mod_90_rad = kNaN;
  double tilt_deg = kNaN;
  std::array<double, 4> yaw_equivalents_rad{kNaN, kNaN, kNaN, kNaN};

  bool ambiguous = false;
  std::vector<nvwa::facts::UnknownReason> reasons;

  // 下游必须按 status 分支，不许把它当连续量用。
  bool usable_for_grasp() const { return status == PoseStatus::kFull; }
  bool usable_for_coarse_alignment() const { return status != PoseStatus::kUnknown; }
  bool has_reason(const char * code) const;
  std::string to_string() const;
};

struct PnpConfig {
  double max_rms_px = 3.0;
  double max_depth_residual_m = 0.050;
  // 两个候选解的 RMS 差小于它就认为"重投影上分不出胜负"。
  double ambiguity_margin_px = 1.5;
  int min_points = 3;
  int depth_window_radius = 2;      // 5x5 中值窗口
  double weight_visibility_1 = 0.5;
  int max_candidate_poses = 24;
  // 少于 6 点时深度是**必需**的 corroborate（R8 表：3 点必须深度支持）。
  bool require_depth = true;
  bool require_depth_below_six_points = true;
};

class PnpSolver
{
public:
  explicit PnpSolver(PnpConfig config = PnpConfig{});

  PoseResult solve(
    const CuboidSpec & spec, const std::vector<Keypoint2D> & keypoints, const CameraModel & camera,
    const DepthSampler * depth = nullptr) const;

  // 调试/评测用：返回未分级的全部候选（已精修）。
  std::vector<PoseCandidate> candidates(
    const CuboidSpec & spec, const std::vector<Keypoint2D> & keypoints, const CameraModel & camera,
    const DepthSampler * depth = nullptr) const;

  const PnpConfig & config() const { return config_; }

private:
  PnpConfig config_;
};

// 8 个角点里实际可用的（visibility >= 1）有几个。
int usable_keypoint_count(const std::vector<Keypoint2D> & keypoints);

// 所有可用角点是否都落在同一个面上（z=0 或 z=side_z），即"共面配置"。
bool is_planar_configuration(const CuboidSpec & spec, const std::vector<Keypoint2D> & keypoints);

// 计算单个候选的深度残差（把 8 个角点投到图像上取深度中值比较）。
double depth_residual(
  const std::array<Vec3, kNumCorners> & object_corners,
  const std::vector<Keypoint2D> & keypoints, const CameraModel & camera,
  const Iso3 & pose_cam_from_object, const DepthSampler & depth, int window_radius,
  int * samples = nullptr);

}  // namespace nvwa::geometry
