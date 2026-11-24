#include "nvwa_geometry/pnp_solver.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <sstream>

namespace nvwa::geometry
{

using nvwa::facts::UnknownReason;

std::string to_string(PoseStatus status)
{
  switch (status) {
    case PoseStatus::kFull:
      return "FULL";
    case PoseStatus::kPartial:
      return "PARTIAL";
    case PoseStatus::kUnknown:
      return "UNKNOWN";
  }
  return "UNKNOWN";
}

std::string to_string(SolveMethod method)
{
  switch (method) {
    case SolveMethod::kNone:
      return "NONE";
    case SolveMethod::kNonplanarMulti:
      return "NONPLANAR_MULTI";
    case SolveMethod::kPlanarIppe:
      return "PLANAR_IPPE";
    case SolveMethod::kThreePoint:
      return "THREE_POINT";
  }
  return "NONE";
}

bool PoseResult::has_reason(const char * code) const
{
  for (const auto & item : reasons) {
    if (item.code == code) {
      return true;
    }
  }
  return false;
}

std::string PoseResult::to_string() const
{
  std::ostringstream oss;
  oss << "Pose{" << nvwa::geometry::to_string(status) << ", "
      << nvwa::geometry::to_string(method) << ", kpts=" << used_keypoints
      << ", cand=" << candidate_count << ", rms=" << rms_px << " px, depth=" << depth_residual_m
      << " m, yaw=" << yaw_rad * 180.0 / M_PI << " deg";
  if (ambiguous) {
    oss << ", AMBIGUOUS";
  }
  if (!reasons.empty()) {
    oss << ", reasons=";
    for (std::size_t i = 0; i < reasons.size(); ++i) {
      oss << (i ? "|" : "") << reasons[i].code;
    }
  }
  oss << "}";
  return oss.str();
}

int usable_keypoint_count(const std::vector<Keypoint2D> & keypoints)
{
  int count = 0;
  for (const Keypoint2D & keypoint : keypoints) {
    if (!keypoint.usable() || keypoint.idx < 0 || keypoint.idx >= kNumCorners) {
      continue;
    }
    if (!std::isfinite(keypoint.u) || !std::isfinite(keypoint.v)) {
      continue;
    }
    ++count;
  }
  return count;
}

bool is_planar_configuration(const CuboidSpec & spec, const std::vector<Keypoint2D> & keypoints)
{
  bool saw_bottom = false;
  bool saw_top = false;
  for (const Keypoint2D & keypoint : keypoints) {
    if (!keypoint.usable() || keypoint.idx < 0 || keypoint.idx >= kNumCorners) {
      continue;
    }
    if (keypoint.idx < 4) {
      saw_bottom = true;
    } else {
      saw_top = true;
    }
  }
  (void)spec;
  // 只看底面或只看顶面 = 共面（IPPE 的适用域）；两面都有点 = 非共面。
  return !(saw_bottom && saw_top);
}

double depth_residual(
  const std::array<Vec3, kNumCorners> & object_corners,
  const std::vector<Keypoint2D> & keypoints, const CameraModel & camera,
  const Iso3 & pose_cam_from_object, const DepthSampler & depth, int window_radius, int * samples)
{
  std::vector<double> residuals;
  const Eigen::Matrix3d rotation = pose_cam_from_object.linear();
  const Vec3 translation = pose_cam_from_object.translation();

  for (const Keypoint2D & keypoint : keypoints) {
    if (!keypoint.usable() || keypoint.idx < 0 || keypoint.idx >= kNumCorners) {
      continue;
    }
    const Vec3 point_cam =
      rotation * object_corners[static_cast<std::size_t>(keypoint.idx)] + translation;
    bool valid = false;
    const Vec2 projected = camera.project(point_cam, &valid);
    if (!valid) {
      continue;
    }
    const auto measured = depth.median_depth(projected.x(), projected.y(), window_radius);
    if (!measured.has_value()) {
      continue;
    }
    // 深度是"位姿的证伪器"，不是第二路独立测量：
    // 角点像素处的深度值来自它所在的那个可见面，所以这里比的是该点的 z，
    // 而不是"角点到相机的斜距"。
    residuals.push_back(std::abs(point_cam.z() - *measured));
  }

  if (samples != nullptr) {
    *samples = static_cast<int>(residuals.size());
  }
  if (residuals.empty()) {
    return kNaN;
  }
  // 中位数：一个被遮挡角点的深度可能采到背景，不能让它决定整体。
  const auto middle = residuals.begin() + static_cast<std::ptrdiff_t>(residuals.size() / 2);
  std::nth_element(residuals.begin(), middle, residuals.end());
  return *middle;
}

namespace
{
cv::Mat camera_matrix(const CameraModel & camera)
{
  cv::Mat matrix = cv::Mat::eye(3, 3, CV_64F);
  matrix.at<double>(0, 0) = camera.k.fx;
  matrix.at<double>(1, 1) = camera.k.fy;
  matrix.at<double>(0, 2) = camera.k.cx;
  matrix.at<double>(1, 2) = camera.k.cy;
  return matrix;
}

Iso3 iso_from_rvec_tvec(const cv::Mat & rvec, const cv::Mat & tvec)
{
  cv::Matx33d rotation;
  cv::Rodrigues(rvec, rotation);
  Iso3 pose = Iso3::Identity();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      pose.linear()(row, col) = rotation(row, col);
    }
  }
  pose.translation() = Vec3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  return pose;
}

std::vector<std::vector<int>> limited_combinations(
  const std::vector<int> & pool, int choose, std::size_t max_count)
{
  std::vector<std::vector<int>> combos;
  const int n = static_cast<int>(pool.size());
  if (choose <= 0 || n < choose) {
    return combos;
  }
  std::vector<int> indices(static_cast<std::size_t>(choose));
  for (int i = 0; i < choose; ++i) {
    indices[static_cast<std::size_t>(i)] = i;
  }
  while (combos.size() < max_count) {
    std::vector<int> combo;
    combo.reserve(static_cast<std::size_t>(choose));
    for (int index : indices) {
      combo.push_back(pool[static_cast<std::size_t>(index)]);
    }
    combos.push_back(std::move(combo));

    int position = choose - 1;
    while (position >= 0 && indices[static_cast<std::size_t>(position)] == n - choose + position) {
      --position;
    }
    if (position < 0) {
      break;
    }
    indices[static_cast<std::size_t>(position)] += 1;
    for (int i = position + 1; i < choose; ++i) {
      indices[static_cast<std::size_t>(i)] = indices[static_cast<std::size_t>(i - 1)] + 1;
    }
  }
  return combos;
}

bool all_finite(const Iso3 & pose)
{
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      if (!std::isfinite(pose.linear()(row, col))) {
        return false;
      }
    }
    if (!std::isfinite(pose.translation()(row))) {
      return false;
    }
  }
  return true;
}
}  // namespace

PnpSolver::PnpSolver(PnpConfig config) : config_(config)
{
  config_.min_points = std::max(3, config_.min_points);
  config_.max_candidate_poses = std::max(1, config_.max_candidate_poses);
}

std::vector<PoseCandidate> PnpSolver::candidates(
  const CuboidSpec & spec, const std::vector<Keypoint2D> & keypoints, const CameraModel & camera,
  const DepthSampler * depth) const
{
  std::vector<PoseCandidate> results;
  if (!camera.k.valid()) {
    return results;
  }
  const auto object_corners = cuboid_object_corners(spec);

  // 可用角点：按可靠性排序（v=2 优先），后面的子集采样也按这个顺序取。
  std::vector<int> order;
  for (std::size_t i = 0; i < keypoints.size(); ++i) {
    const Keypoint2D & keypoint = keypoints[i];
    if (!keypoint.usable() || keypoint.idx < 0 || keypoint.idx >= kNumCorners) {
      continue;
    }
    if (!std::isfinite(keypoint.u) || !std::isfinite(keypoint.v)) {
      continue;
    }
    order.push_back(static_cast<int>(i));
  }
  if (static_cast<int>(order.size()) < config_.min_points) {
    return results;
  }
  std::stable_sort(
    order.begin(), order.end(),
    [&](int a, int b) {return keypoints[static_cast<std::size_t>(a)].visibility >
      keypoints[static_cast<std::size_t>(b)].visibility;});

  const cv::Mat k_matrix = camera_matrix(camera);
  const cv::Mat distortion;  // 空 = 无畸变（Azure Kinect 深度已对齐到彩色图）

  const auto build_points = [&](const std::vector<int> & selection, std::vector<cv::Point3f> & object_pts,
      std::vector<cv::Point2f> & image_pts) {
      object_pts.clear();
      image_pts.clear();
      for (int index : selection) {
        const Keypoint2D & keypoint = keypoints[static_cast<std::size_t>(index)];
        const Vec3 & corner = object_corners[static_cast<std::size_t>(keypoint.idx)];
        object_pts.emplace_back(
          static_cast<float>(corner.x()), static_cast<float>(corner.y()),
          static_cast<float>(corner.z()));
        image_pts.emplace_back(static_cast<float>(keypoint.u), static_cast<float>(keypoint.v));
      }
    };

  std::vector<Iso3> initial_poses;
  const auto add_solutions = [&](const std::vector<cv::Mat> & rvecs, const std::vector<cv::Mat> & tvecs) {
      for (std::size_t i = 0; i < rvecs.size() && i < tvecs.size(); ++i) {
        const Iso3 pose = iso_from_rvec_tvec(rvecs[i], tvecs[i]);
        if (all_finite(pose)) {
          initial_poses.push_back(pose);
        }
      }
    };

  // (1) 三点：只有 solveP3P 能给多解。
  if (order.size() == 3) {
    std::vector<cv::Point3f> object_pts;
    std::vector<cv::Point2f> image_pts;
    build_points(order, object_pts, image_pts);
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    try {
      cv::solveP3P(object_pts, image_pts, k_matrix, distortion, rvecs, tvecs, cv::SOLVEPNP_P3P);
    } catch (const cv::Exception &) {
      // OpenCV 在退化配置下会抛异常；当成"没有候选"，不吞掉上层逻辑。
    }
    add_solutions(rvecs, tvecs);
  } else {
    // (2) 全局初值：EPNP 一个解。
    {
      std::vector<cv::Point3f> object_pts;
      std::vector<cv::Point2f> image_pts;
      build_points(order, object_pts, image_pts);
      std::vector<cv::Mat> rvecs;
      std::vector<cv::Mat> tvecs;
      try {
        cv::solvePnPGeneric(
          object_pts, image_pts, k_matrix, distortion, rvecs, tvecs, false, cv::SOLVEPNP_EPNP);
      } catch (const cv::Exception &) {
      }
      add_solutions(rvecs, tvecs);
    }

    // (3) 共面：IPPE 给两个镜像解，这是最常见的二义性来源。
    if (is_planar_configuration(spec, keypoints)) {
      std::vector<cv::Point3f> object_pts;
      std::vector<cv::Point2f> image_pts;
      build_points(order, object_pts, image_pts);
      std::vector<cv::Mat> rvecs;
      std::vector<cv::Mat> tvecs;
      try {
        cv::solvePnPGeneric(
          object_pts, image_pts, k_matrix, distortion, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
      } catch (const cv::Exception &) {
      }
      add_solutions(rvecs, tvecs);
    }

    // (4) 4 点子集 AP3P：脏视角下 EPNP 的局部极小要靠这些候选兜住。
    const std::size_t combo_budget = static_cast<std::size_t>(
      std::max(2, config_.max_candidate_poses / 3));
    const auto combos = limited_combinations(order, 4, combo_budget);
    for (const auto & combo : combos) {
      std::vector<cv::Point3f> object_pts;
      std::vector<cv::Point2f> image_pts;
      build_points(combo, object_pts, image_pts);
      std::vector<cv::Mat> rvecs;
      std::vector<cv::Mat> tvecs;
      try {
        cv::solvePnPGeneric(
          object_pts, image_pts, k_matrix, distortion, rvecs, tvecs, false, cv::SOLVEPNP_AP3P);
      } catch (const cv::Exception &) {
      }
      add_solutions(rvecs, tvecs);
      if (initial_poses.size() >= static_cast<std::size_t>(config_.max_candidate_poses)) {
        break;
      }
    }
  }

  // (5) 每个候选都精修 + 打分 + 深度证伪。
  for (const Iso3 & initial : initial_poses) {
    RefineOptions refine_options;
    refine_options.weight_v1 = config_.weight_visibility_1;
    const RefineResult refined =
      refine_pose(object_corners, keypoints, camera, initial, refine_options);
    if (!refined.ok || !std::isfinite(refined.weighted_rms_px)) {
      continue;
    }

    PoseCandidate candidate;
    candidate.pose_cam_from_object = refined.pose_cam_from_object;
    candidate.rms_px = refined.weighted_rms_px;
    if (depth != nullptr && depth->valid()) {
      candidate.depth_residual_m = depth_residual(
        object_corners, keypoints, camera, candidate.pose_cam_from_object, *depth,
        config_.depth_window_radius, &candidate.depth_samples);
      candidate.depth_ok = std::isfinite(candidate.depth_residual_m) &&
        candidate.depth_residual_m <= config_.max_depth_residual_m;
    }

    bool duplicate = false;
    for (const PoseCandidate & existing : results) {
      if (poses_equivalent(existing.pose_cam_from_object, candidate.pose_cam_from_object)) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) {
      continue;
    }
    results.push_back(candidate);
  }

  std::stable_sort(
    results.begin(), results.end(),
    [](const PoseCandidate & a, const PoseCandidate & b) {return a.rms_px < b.rms_px;});

  // 候选太多时只留最好的若干个（下游只需要"有没有第二个像样的解"）。
  if (results.size() > static_cast<std::size_t>(config_.max_candidate_poses)) {
    results.resize(static_cast<std::size_t>(config_.max_candidate_poses));
  }
  return results;
}

PoseResult PnpSolver::solve(
  const CuboidSpec & spec, const std::vector<Keypoint2D> & keypoints, const CameraModel & camera,
  const DepthSampler * depth) const
{
  PoseResult result;
  const auto object_corners = cuboid_object_corners(spec);

  result.used_keypoints = usable_keypoint_count(keypoints);
  if (!camera.k.valid()) {
    result.reasons.push_back({nvwa::facts::reason::kFrameUnknown, "invalid intrinsics"});
    return result;
  }
  if (result.used_keypoints < config_.min_points) {
    result.reasons.push_back(
      {nvwa::facts::reason::kTooFewKeypoints,
        std::to_string(result.used_keypoints) + " < " + std::to_string(config_.min_points)});
    return result;
  }

  const bool planar = is_planar_configuration(spec, keypoints);
  const bool has_depth = depth != nullptr && depth->valid();

  auto candidates = this->candidates(spec, keypoints, camera, depth);
  result.candidate_count = static_cast<int>(candidates.size());
  if (candidates.empty()) {
    result.reasons.push_back({nvwa::facts::reason::kBadReprojection, "no viable candidate"});
    return result;
  }

  // 只保留重投影可接受的候选。
  std::vector<PoseCandidate> viable;
  for (const PoseCandidate & candidate : candidates) {
    if (std::isfinite(candidate.rms_px) && candidate.rms_px <= config_.max_rms_px) {
      viable.push_back(candidate);
    }
  }
  if (viable.empty()) {
    result.rms_px = candidates.front().rms_px;
    result.reasons.push_back(
      {nvwa::facts::reason::kBadReprojection,
        std::to_string(candidates.front().rms_px) + " px > " +
        std::to_string(config_.max_rms_px) + " px"});
    return result;
  }

  // 二义性：两个解在重投影上分不出胜负。
  bool resolved_by_depth = false;
  PoseCandidate chosen = viable.front();
  if (viable.size() >= 2 && (viable[1].rms_px - viable[0].rms_px) < config_.ambiguity_margin_px) {
    result.ambiguous = true;
    const bool depth_available =
      viable[0].depth_samples > 0 && viable[1].depth_samples > 0;
    if (depth_available) {
      const bool first_ok = viable[0].depth_ok;
      const bool second_ok = viable[1].depth_ok;
      if (first_ok && !second_ok) {
        chosen = viable[0];
        resolved_by_depth = true;
      } else if (!first_ok && second_ok) {
        // 重投影上更好的那个被深度否了：说明它沿光轴整体缩放错了。
        chosen = viable[1];
        resolved_by_depth = true;
      } else {
        result.reasons.push_back(
          {nvwa::facts::reason::kAmbiguousSolution,
            "two solutions within " + std::to_string(viable[1].rms_px - viable[0].rms_px) +
            " px, depth cannot separate"});
        return result;
      }
    } else {
      result.reasons.push_back(
        {nvwa::facts::reason::kAmbiguousSolution, "no depth to resolve mirror ambiguity"});
      return result;
    }
  }

  result.pose_cam_from_object = chosen.pose_cam_from_object;
  result.rms_px = chosen.rms_px;
  result.depth_residual_m = chosen.depth_residual_m;
  result.depth_samples = chosen.depth_samples;

  // 深度证伪：缺深度就不许声称精确位姿（3 点尤其如此）。
  const bool need_depth =
    has_depth ? config_.require_depth
    : (config_.require_depth || (config_.require_depth_below_six_points && result.used_keypoints < 6));
  if (need_depth) {
    if (chosen.depth_samples == 0) {
      result.reasons.push_back({nvwa::facts::reason::kDepthMissing, "no depth samples at corners"});
      return result;
    }
    if (!(result.depth_residual_m <= config_.max_depth_residual_m)) {
      result.reasons.push_back(
        {nvwa::facts::reason::kDepthResidualHigh,
          std::to_string(result.depth_residual_m) + " m > " +
          std::to_string(config_.max_depth_residual_m) + " m"});
      return result;
    }
  }

  // 解把可见角点放到相机后方 -> 这条解不成立（refine 已经把这种解的 RMS 记成 inf）。
  const auto residuals = reprojection_residuals(object_corners, keypoints, camera,
      result.pose_cam_from_object);
  for (double residual : residuals) {
    if (!std::isfinite(residual)) {
      result.reasons.push_back({nvwa::facts::reason::kBehindCamera, "corner behind camera"});
      return result;
    }
  }

  // 分级：点数决定上限，二义性只能靠深度解除时降为 PARTIAL。
  if (result.used_keypoints == 3) {
    result.status = PoseStatus::kPartial;
    result.method = SolveMethod::kThreePoint;
  } else if (result.used_keypoints >= 6 && !resolved_by_depth) {
    result.status = PoseStatus::kFull;
    result.method = planar ? SolveMethod::kPlanarIppe : SolveMethod::kNonplanarMulti;
  } else {
    result.status = PoseStatus::kPartial;
    result.method = planar ? SolveMethod::kPlanarIppe : SolveMethod::kNonplanarMulti;
  }

  result.yaw_rad = yaw_from_pose(result.pose_cam_from_object);
  result.tilt_deg = tilt_deg_from_pose(result.pose_cam_from_object);
  if (std::isfinite(result.yaw_rad)) {
    const double folded = normalize_angle_rad(
      result.yaw_rad - 0.5 * M_PI * std::floor((result.yaw_rad + 0.25 * M_PI) / (0.5 * M_PI)));
    result.yaw_mod_90_rad = folded;
    result.yaw_equivalents_rad = yaw_equivalents_rad(result.yaw_rad);
  }
  return result;
}

}  // namespace nvwa::geometry
