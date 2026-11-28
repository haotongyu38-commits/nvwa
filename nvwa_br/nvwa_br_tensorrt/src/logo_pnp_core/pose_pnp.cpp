#include "meic_vision_servo/pose_pnp.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace meic_vision_servo
{
namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

cv::Vec3d to_vec3d(const cv::Mat & matrix)
{
  cv::Mat as_double;
  matrix.convertTo(as_double, CV_64F);
  const cv::Mat flat = as_double.reshape(1, 1);  // 1 行 n 列
  if (flat.cols < 3) {
    return cv::Vec3d(kNaN, kNaN, kNaN);
  }
  return cv::Vec3d(flat.at<double>(0, 0), flat.at<double>(0, 1), flat.at<double>(0, 2));
}

double rotation_angle_between(const cv::Vec3d & a, const cv::Vec3d & b)
{
  cv::Matx33d ra;
  cv::Matx33d rb;
  cv::Rodrigues(a, ra);
  cv::Rodrigues(b, rb);
  const cv::Matx33d delta = ra.t() * rb;
  const double trace = delta(0, 0) + delta(1, 1) + delta(2, 2);
  const double cosine = std::max(-1.0, std::min(1.0, (trace - 1.0) * 0.5));
  return std::acos(cosine);
}

double hull_area_px(const std::vector<cv::Point2f> & points)
{
  if (points.size() < 3) {
    return 0.0;
  }
  std::vector<cv::Point2f> hull;
  cv::convexHull(points, hull);
  return std::fabs(cv::contourArea(hull));
}

double reprojection_rms(
  const std::vector<cv::Point3f> & object, const std::vector<cv::Point2f> & image,
  const cv::Vec3d & rvec, const cv::Vec3d & tvec, const cv::Mat & camera_matrix,
  const cv::Mat & dist_coeffs)
{
  if (object.empty()) {
    return kNaN;
  }
  std::vector<cv::Point2f> projected;
  try {
    cv::projectPoints(object, rvec, tvec, camera_matrix, dist_coeffs, projected);
  } catch (const cv::Exception &) {
    return kNaN;
  }
  if (projected.size() != image.size()) {
    return kNaN;
  }
  double sum = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    const double dx = projected[i].x - image[i].x;
    const double dy = projected[i].y - image[i].y;
    sum += dx * dx + dy * dy;
  }
  return std::sqrt(sum / static_cast<double>(projected.size()));
}

std::vector<double> per_point_residuals(
  const std::vector<cv::Point3f> & object, const std::vector<cv::Point2f> & image,
  const cv::Vec3d & rvec, const cv::Vec3d & tvec, const cv::Mat & camera_matrix,
  const cv::Mat & dist)
{
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object, rvec, tvec, camera_matrix, dist, projected);
  std::vector<double> residual(projected.size());
  for (size_t i = 0; i < projected.size(); ++i) {
    residual[i] = cv::norm(projected[i] - image[i]);
  }
  return residual;
}

bool all_positive_depth(
  const std::vector<cv::Point3f> & object, const cv::Vec3d & rvec, const cv::Vec3d & tvec,
  double min_depth_m)
{
  cv::Matx33d rotation;
  cv::Rodrigues(rvec, rotation);
  for (const cv::Point3f & point : object) {
    const cv::Vec3d camera = rotation * cv::Vec3d(point.x, point.y, point.z) + tvec;
    if (!(camera[2] > min_depth_m)) {
      return false;
    }
  }
  return true;
}

struct Candidate
{
  cv::Vec3d rvec;
  cv::Vec3d tvec;
  double rms_px = kNaN;
  bool positive_depth = false;
  int used = 0;  // 参与该解的点数：剔除外点后可能与输入点数不同
};

double reference_range(const Candidate & candidate, const cv::Point3f & reference)
{
  cv::Matx33d rotation;
  cv::Rodrigues(candidate.rvec, rotation);
  return cv::norm(rotation * cv::Vec3d(reference.x, reference.y, reference.z) + candidate.tvec);
}
}  // namespace

PnpResult solve_logo_pnp_planar(
  const std::vector<Point2> & image_px, const std::vector<cv::Point3f> & object_m,
  const cv::Point3f & reference, const Intrinsics & intrinsics, const cv::Mat & dist_coeffs,
  const PosePnpConfig & config, const PnpResult * previous)
{
  PnpResult result;
  if (!intrinsics.valid()) {
    result.reason = "INVALID_INTRINSICS";
    return result;
  }

  // ---- 1. 收集可用对应点（NaN 的像素点直接跳过，不当 0 用）----
  std::vector<cv::Point3f> object;
  std::vector<cv::Point2f> image;
  const std::size_t pairs = std::min(image_px.size(), object_m.size());
  object.reserve(pairs);
  image.reserve(pairs);
  for (std::size_t i = 0; i < pairs; ++i) {
    if (!std::isfinite(image_px[i].x) || !std::isfinite(image_px[i].y)) {
      continue;
    }
    object.push_back(object_m[i]);
    image.push_back(cv::Point2f(
        static_cast<float>(image_px[i].x), static_cast<float>(image_px[i].y)));
  }
  result.used = static_cast<int>(object.size());
  if (static_cast<int>(object.size()) < config.min_points) {
    result.reason = "INSUFFICIENT_POINTS";
    return result;
  }

  const cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
      intrinsics.fx, 0.0, intrinsics.cx,
      0.0, intrinsics.fy, intrinsics.cy,
      0.0, 0.0, 1.0);
  const cv::Mat dist = dist_coeffs.empty() ? cv::Mat() : dist_coeffs;

  // ---- 2. 物体侧平面性：点近共线时平面位姿无意义 ----
  {
    // 注意：cv::Mat(std::vector<Point3f>) 得到的是 n×1 的**三通道**矩阵，
    // 而 cv::SVD::compute 只接受单通道 CV_32F/CV_64F。不 reshape 会在运行时
    // 抛 OpenCV 断言 —— 这条不是"测试写错了"，是生产路径上的真实崩溃点。
    const cv::Mat as_matrix = cv::Mat(object).reshape(1);  // n x 3 单通道 CV_32F
    // cv::mean 对 n×3 单通道矩阵只填 mean[0]（全体元素均值），mean[1]/mean[2] 恒为 0，
    // 直接减 Scalar(mean[0],mean[1],mean[2]) 只把第一列平移到零，另外两列没动。
    // 平移会改变奇异值，所以这里必须逐列求均值。
    // cv::subtract 不做行广播（n×3 减 1×3 会直接断言），这里逐列手工减。
    double column_mean[3] = {0.0, 0.0, 0.0};
    for (int row = 0; row < as_matrix.rows; ++row) {
      const float * values = as_matrix.ptr<float>(row);
      for (int col = 0; col < 3; ++col) {
        column_mean[col] += values[col];
      }
    }
    for (double & value : column_mean) {
      value /= static_cast<double>(as_matrix.rows);
    }
    cv::Mat centered = as_matrix.clone();
    for (int row = 0; row < centered.rows; ++row) {
      float * values = centered.ptr<float>(row);
      for (int col = 0; col < 3; ++col) {
        values[col] -= static_cast<float>(column_mean[col]);
      }
    }
    cv::Mat singular;
    cv::SVD::compute(centered, singular);
    const double s0 = singular.rows > 0 ? singular.at<float>(0, 0) : 0.0F;
    const double s1 = singular.rows > 1 ? singular.at<float>(1, 0) : 0.0F;
    result.planarity = s0 > 0.0 ? s1 / s0 : 0.0;
    if (!(result.planarity >= config.min_planarity)) {
      result.reason = "DEGENERATE_COLLINEAR";
      return result;
    }
  }

  // ---- 3. 图像侧覆盖度：点全挤在一处时"位姿"只是几个像素的噪声放大 ----
  {
    const double area = hull_area_px(image);
    const cv::Rect2f box = cv::boundingRect(image);
    const double box_area = static_cast<double>(box.width) * static_cast<double>(box.height);
    result.coverage = box_area > 0.0 ? area / box_area : 0.0;
    if (!(result.coverage >= config.min_coverage)) {
      result.reason = "LOW_COVERAGE";
      return result;
    }
  }

  // ---- 4. RANSAC 剔外点 ----
  //
  // logo 是**共面**的（9 个点 Z 全为 0）。EPnP 在共面点集上病态，
  // `solvePnPRansac + SOLVEPNP_EPNP` 会频繁返回 ok=false 且 inliers 为空，
  // 于是整帧被判 RANSAC_INLIERS_LOW —— 明明点是对的也量不出距离。
  // 先试专为平面目标设计的 IPPE，失败再退回 EPnP 作为兜底。
  std::vector<int> inliers;
  {
    cv::Vec3d ransac_rvec;
    cv::Vec3d ransac_tvec;
    bool ok = false;
    const auto try_ransac = [&](int method) {
      std::vector<int> found;
      cv::Vec3d rv;
      cv::Vec3d tv;
      bool good = false;
      try {
        good = cv::solvePnPRansac(
          object, image, camera_matrix, dist, rv, tv, false,
          config.ransac_iterations, config.ransac_reprojection_px,
          config.ransac_confidence, found, method);
      } catch (const cv::Exception &) {
        good = false;
      }
      if (good && found.size() > inliers.size()) {
        inliers = std::move(found);
        ransac_rvec = rv;
        ransac_tvec = tv;
        return true;
      }
      return false;
    };
    // 实测（OpenCV 4.10，共面 9 点，合成真值 t=(0.35,-0.10,1.20)）：
    //   solvePnPRansac + ITERATIVE / EPNP / IPPE / SQPNP -> ok=0, inliers=0（全部失败）
    //   solvePnPRansac + P3P / AP3P                       -> ok=1, inliers=9（成功）
    // 原因：RANSAC 用的是**最小子集**求解器，EPnP/IPPE 这类全局解法在
    // 最小子集上不稳定。P3P 才是这里该用的。
    ok = try_ransac(cv::SOLVEPNP_P3P) || try_ransac(cv::SOLVEPNP_AP3P) ||
         try_ransac(cv::SOLVEPNP_EPNP);
    if (!ok || static_cast<int>(inliers.size()) < config.min_inliers) {
      // 兜底：RANSAC 的最小子集求解在**小角度/带噪声**的点集上仍可能凑不出
      // 6 个内点，但点本身是好的。此时不直接判死，而是把全部有效点交给后面的
      // 平面解 + 重投影 RMS 校验去否决 —— 否决权仍在几何检查，不在 RANSAC。
      if (static_cast<int>(object.size()) >= config.min_points) {
        inliers.clear();
        for (int i = 0; i < static_cast<int>(object.size()); ++i) inliers.push_back(i);
      } else {
        result.inliers = static_cast<int>(inliers.size());
        result.reason = "RANSAC_INLIERS_LOW";
        return result;
      }
    }
  }
  result.inliers = static_cast<int>(inliers.size());

  std::vector<cv::Point3f> object_in;
  std::vector<cv::Point2f> image_in;
  object_in.reserve(inliers.size());
  image_in.reserve(inliers.size());
  for (int index : inliers) {
    if (index < 0 || index >= static_cast<int>(object.size())) {
      continue;
    }
    object_in.push_back(object[static_cast<std::size_t>(index)]);
    image_in.push_back(image[static_cast<std::size_t>(index)]);
  }
  if (static_cast<int>(object_in.size()) < config.min_points) {
    result.reason = "RANSAC_INLIERS_LOW";
    return result;
  }

  // ---- 5. 平面多解：IPPE 在内点上求 1–2 个候选 ----
  std::vector<Candidate> candidates;
  {
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    int solutions = 0;
    try {
      solutions = cv::solvePnPGeneric(
        object_in, image_in, camera_matrix, dist, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    } catch (const cv::Exception &) {
      solutions = 0;
    }
    result.solutions = solutions;
    for (int i = 0; i < solutions; ++i) {
      Candidate candidate;
      candidate.rvec = to_vec3d(rvecs[static_cast<std::size_t>(i)]);
      candidate.tvec = to_vec3d(tvecs[static_cast<std::size_t>(i)]);
      if (!std::isfinite(candidate.tvec[2])) {
        continue;
      }
      candidate.positive_depth =
        all_positive_depth(object_in, candidate.rvec, candidate.tvec, config.min_depth_m);
      candidate.rms_px = reprojection_rms(
        object_in, image_in, candidate.rvec, candidate.tvec, camera_matrix, dist);
      candidates.push_back(candidate);
    }
    if (candidates.empty()) {
      // IPPE 不可用时退一步：用迭代解，但仍走**同一套**门控（正深度/重投影/跳变），
      // 不因为"换了个求解器"就放宽判据。
      Candidate candidate;
      candidate.rvec = cv::Vec3d(0.0, 0.0, 0.0);
      candidate.tvec = cv::Vec3d(0.0, 0.0, 0.0);
      bool ok = false;
      try {
        ok = cv::solvePnP(
          object_in, image_in, camera_matrix, dist, candidate.rvec, candidate.tvec, false,
          cv::SOLVEPNP_ITERATIVE);
      } catch (const cv::Exception &) {
        ok = false;
      }
      if (!ok) {
        result.reason = "PNP_FAILED";
        return result;
      }
      candidate.positive_depth =
        all_positive_depth(object_in, candidate.rvec, candidate.tvec, config.min_depth_m);
      candidate.rms_px = reprojection_rms(
        object_in, image_in, candidate.rvec, candidate.tvec, camera_matrix, dist);
      candidates.push_back(candidate);
      result.solutions = 1;
    }
  }

  // ---- 6. 只保留"正深度且重投影达标"的候选 ----
  std::vector<Candidate> usable;
  bool any_positive = false;
  for (const Candidate & candidate : candidates) {
    if (candidate.positive_depth) {
      any_positive = true;
    }
    if (candidate.positive_depth && std::isfinite(candidate.rms_px) &&
      candidate.rms_px <= config.max_rms_px)
    {
      usable.push_back(candidate);
    }
  }
  // ---- 6.5 单点外点剔除 ----
  // 一个关键点定位偏了就能把灵活度很高的 RMS 顶过阈值，其余点其实自洽。
  // 只在"某个点明显偏离中位数"时才剔除，整体形状不匹配的情况不做掩盖。
  if (usable.empty()) {
    for (const Candidate & start : candidates) {
      if (!start.positive_depth || !std::isfinite(start.rms_px)) {
        continue;
      }
      std::vector<cv::Point3f> object_kept = object_in;
      std::vector<cv::Point2f> image_kept = image_in;
      Candidate current = start;
      // 只允许剔除 1 个点，且剔除后至少留 6 个：放宽到 2 个时，
      // 整体形状不匹配也能靠"多点几个"被凑过阈值，那就失去意义了。
      const int floor_points = std::max(config.min_points, 6);
      for (int attempt = 0; attempt < 1; ++attempt) {
        if (static_cast<int>(object_kept.size()) <= floor_points) {
          break;
        }
        std::vector<double> residual = per_point_residuals(
          object_kept, image_kept, current.rvec, current.tvec, camera_matrix, dist);
        std::vector<double> sorted = residual;
        std::sort(sorted.begin(), sorted.end());
        const double median = sorted[sorted.size() / 2];
        const size_t worst = static_cast<size_t>(
          std::max_element(residual.begin(), residual.end()) - residual.begin());
        if (!(median > 0.0) || residual[worst] < 2.0 * median) {
          break;
        }
        object_kept.erase(object_kept.begin() + static_cast<long>(worst));
        image_kept.erase(image_kept.begin() + static_cast<long>(worst));
        Candidate candidate;
        bool ok = true;
        try {
          cv::solvePnP(
            object_kept, image_kept, camera_matrix, dist, candidate.rvec, candidate.tvec,
            false, cv::SOLVEPNP_IPPE);
        } catch (const cv::Exception &) {
          ok = false;
        }
        if (!ok) {
          break;
        }
        candidate.positive_depth = all_positive_depth(
          object_kept, candidate.rvec, candidate.tvec, config.min_depth_m);
        candidate.rms_px = reprojection_rms(
          object_kept, image_kept, candidate.rvec, candidate.tvec, camera_matrix, dist);
        candidate.used = static_cast<int>(object_kept.size());
        current = candidate;
        // 必须明显改善才算真的"剔掉了坏点"：只是把阈值凑过去不算
        const bool improved =
          std::isfinite(candidate.rms_px) && candidate.rms_px <= 0.5 * start.rms_px;
        if (improved && candidate.positive_depth && candidate.rms_px <= config.max_rms_px) {
          usable.push_back(candidate);
          break;
        }
      }
      if (!usable.empty()) {
        break;
      }
    }
  }
  if (usable.empty()) {
    result.reason = any_positive ? "REPROJECTION_EXCEEDED" : "DEPTH_NEGATIVE";
    // 拒绝时也把实测残差带出来：只知道"超了"分不清是阈值该放宽还是关键点本身错。
    double best_rms = std::numeric_limits<double>::quiet_NaN();
    for (const Candidate & candidate : candidates) {
      if (candidate.positive_depth && std::isfinite(candidate.rms_px) &&
        (!std::isfinite(best_rms) || candidate.rms_px < best_rms))
      {
        best_rms = candidate.rms_px;
      }
    }
    result.rms_px = best_rms;
    result.used = static_cast<int>(object_in.size());
    // 拒绝也要带出位姿：没有它就算不了逐点残差，也就说不出是哪个关键点错。
    const Candidate * best = nullptr;
    for (const Candidate & candidate : candidates) {
      if (candidate.positive_depth && std::isfinite(candidate.rms_px) &&
        (!best || candidate.rms_px < best->rms_px))
      {
        best = &candidate;
      }
    }
    if (best != nullptr) {
      result.rvec = best->rvec;
      result.tvec = best->tvec;
      result.has_candidate_pose = true;
    }
    return result;
  }
  std::sort(
    usable.begin(), usable.end(),
    [](const Candidate & a, const Candidate & b) { return a.rms_px < b.rms_px; });

  // ---- 7. 平面二义性 ----
  Candidate chosen = usable.front();
  if (usable.size() >= 2 &&
    (usable[1].rms_px - usable[0].rms_px) < config.ambiguity_margin_px &&
    config.ambiguity_margin_px > 0.0)
  {
    // 两解在重投影上分不开。唯一的合法出路是"上一帧站在哪一边" —— 运动连续性。
    bool resolved = false;
    if (previous != nullptr && previous->valid) {
      const double angle0 = rotation_angle_between(previous->rvec, usable[0].rvec);
      const double angle1 = rotation_angle_between(previous->rvec, usable[1].rvec);
      const double move0 = cv::norm(usable[0].tvec - previous->tvec);
      const double move1 = cv::norm(usable[1].tvec - previous->tvec);
      if (config.max_jump_m > 0.0 && config.max_jump_deg > 0.0) {
        const double limit_rad = config.max_jump_deg * M_PI / 180.0;
        const bool ok0 = angle0 <= limit_rad && move0 <= config.max_jump_m;
        const bool ok1 = angle1 <= limit_rad && move1 <= config.max_jump_m;
        if (ok0 != ok1) {
          chosen = ok0 ? usable[0] : usable[1];
          resolved = true;
        } else if (ok0 && ok1) {
          chosen = (angle0 + move0) <= (angle1 + move1) ? usable[0] : usable[1];
          resolved = true;
        }
      }
    }
    if (!resolved) {
      // 连续性也消解不了。这时**不能**一律拒绝：先看两解到底在哪个量上分歧。
      // 镜像解主要改变倾角，参考点距离几乎不变 —— 距离仍可观测，倾角不可观测。
      double min_range = std::numeric_limits<double>::infinity();
      double max_range = -std::numeric_limits<double>::infinity();
      for (const Candidate & candidate : usable) {
        const double range = reference_range(candidate, reference);
        min_range = std::min(min_range, range);
        max_range = std::max(max_range, range);
      }
      const double spread = max_range - min_range;
      result.rvec = chosen.rvec;
      result.tvec = chosen.tvec;
      result.has_candidate_pose = true;
      result.rms_px = chosen.rms_px;
      result.range_spread_m = spread;
      // 绝对 + 相对双判据：近距离看绝对（1cm），远距离按比例放宽（0.5%/m）。
      const double effective_tolerance = std::max(
        config.ambiguity_range_tolerance_m, config.ambiguity_range_relative * max_range);
      if (effective_tolerance > 0.0 && spread <= effective_tolerance) {
        // 距离可信、倾角不可信 —— 只输出距离，yaw 留 NaN
        result.tilt_ambiguous = true;
      } else {
        result.reason = "PLANAR_AMBIGUOUS";
        return result;
      }
    }
  }

  // ---- 8. 跳变检查（只在有上一帧有效解时）----
  if (previous != nullptr && previous->valid &&
    config.max_jump_m > 0.0 && config.max_jump_deg > 0.0)
  {
    const double move = cv::norm(chosen.tvec - previous->tvec);
    bool jumped = move > config.max_jump_m;
    // 倾角不可观测时不拿它做跳变判据：那个角度本来就没有意义，
    // 用它拒帧会把一段本来正常的接近过程整段拒掉。
    if (!result.tilt_ambiguous) {
      const double angle = rotation_angle_between(previous->rvec, chosen.rvec);
      jumped = jumped || angle > config.max_jump_deg * M_PI / 180.0;
    }
    if (jumped) {
      result.rms_px = chosen.rms_px;
      result.reason = "JUMP_EXCEEDED";
      return result;
    }
  }

  // ---- 9. 输出 ----
  result.rvec = chosen.rvec;
  result.tvec = chosen.tvec;
  result.has_candidate_pose = true;
  result.rms_px = chosen.rms_px;
  result.used = chosen.used > 0 ? chosen.used : static_cast<int>(object_in.size());

  cv::Matx33d rotation;
  cv::Rodrigues(chosen.rvec, rotation);
  const cv::Vec3d reference_camera =
    rotation * cv::Vec3d(reference.x, reference.y, reference.z) + chosen.tvec;
  result.t_z_m = reference_camera[2];
  result.range_m = cv::norm(reference_camera);
  if (!result.tilt_ambiguous) {
    result.yaw_rad = std::atan2(rotation(1, 0), rotation(0, 0));
    result.reason.clear();
  } else {
    // 明确留空：距离/深度是可信的，倾角不是。不填一个"看起来正常"的 yaw。
    result.yaw_rad = std::numeric_limits<double>::quiet_NaN();
    result.reason = "TILT_AMBIGUOUS";
  }
  result.valid = true;
  return result;
}
}  // namespace meic_vision_servo
