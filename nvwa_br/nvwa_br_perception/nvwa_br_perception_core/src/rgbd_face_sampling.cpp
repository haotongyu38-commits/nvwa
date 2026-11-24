#include "nvwa_br_perception_core/rgbd_face_sampling.hpp"

#include <cmath>

namespace nvwa::perception
{
  namespace
  {
    // 边界判据一律"含等号 + 1e-9 容差"：0.012 这种阈值用 double 表示时，
    // 10.012 - 10.000 可能得到 0.01200000000000045，严格大于会误判边界为失败。
    constexpr double kEpsilon = 1e-9;

    bool finite_positive(double value)
    {
      return std::isfinite(value) && value > 0.0;
    }
  } // namespace

  RgbdSyncCheck check_face_geometry_sync(
      double geometry_observed_at_s, double rgb_observed_at_s, double depth_observed_at_s,
      double tolerance_s)
  {
    RgbdSyncCheck check;
    const auto invalid = [](double value)
    { return !std::isfinite(value) || value <= 0.0; };
    if (invalid(geometry_observed_at_s) || invalid(rgb_observed_at_s) ||
        invalid(depth_observed_at_s))
    {
      // 三个时刻缺一个就无法判断"是不是同一帧"。不许当成 0 时差放过去。
      check.reason = "FACE_TIME_INVALID";
      return check;
    }
    const double rgb_skew = std::fabs(geometry_observed_at_s - rgb_observed_at_s);
    const double depth_skew = std::fabs(geometry_observed_at_s - depth_observed_at_s);
    check.skew_s = std::max(rgb_skew, depth_skew);
    if (check.skew_s > tolerance_s)
    {
      check.reason = "FACE_GEOMETRY_RGBD_UNSYNCED";
      return check;
    }
    check.ok = true;
    check.reason.clear();
    return check;
  }

  RgbdSyncCheck check_rgbd_sync(
      double rgb_stamp_s, int rgb_width, int rgb_height,
      double depth_stamp_s, int depth_width, int depth_height,
      const common::config::TopOrientationConfig &config)
  {
    RgbdSyncCheck check;
    if (!std::isfinite(rgb_stamp_s) || !std::isfinite(depth_stamp_s) ||
        rgb_width <= 0 || rgb_height <= 0 || depth_width <= 0 || depth_height <= 0)
    {
      check.reason = "RGBD_UNOBSERVED";
      return check;
    }
    // 分辨率不同意味着深度没有配准到彩色光学帧：此时"同名列行"不对应同一方向。
    // 只比尺寸不够严格（同尺寸也可能未配准），但至少能拦住明显不一致的配置。
    if (rgb_width != depth_width || rgb_height != depth_height)
    {
      check.reason = "RGBD_SIZE_MISMATCH";
      check.skew_s = std::fabs(rgb_stamp_s - depth_stamp_s);
      return check;
    }
    check.skew_s = std::fabs(rgb_stamp_s - depth_stamp_s);
    if (!finite_positive(config.rgbd_sync_tolerance_s))
    {
      check.reason = "RGBD_SYNC_TOLERANCE_INVALID";
      return check;
    }
    if (check.skew_s > config.rgbd_sync_tolerance_s + kEpsilon)
    {
      check.reason = "RGBD_UNSYNCED";
      return check;
    }
    check.ok = true;
    check.reason.clear();
    return check;
  }

  FaceSampleOutcome collect_face_samples(
      const common::Vec3 &face_normal, const common::Vec3 &face_centroid,
      const std::vector<ColoredPoint> &samples,
      const common::config::TopOrientationConfig &config)
  {
    FaceSampleOutcome outcome;
    if (!std::isfinite(face_normal.x) || !std::isfinite(face_normal.y) ||
        !std::isfinite(face_normal.z) || face_normal.norm() <= 1e-9)
    {
      outcome.reason = "FACE_NORMAL_UNKNOWN";
      return outcome;
    }
    if (!finite_positive(config.face_plane_tolerance_m) || !finite_positive(config.face_edge_m))
    {
      outcome.reason = "FACE_CONFIG_INVALID";
      return outcome;
    }
    const common::Vec3 normal = face_normal.normalized();
    // 200 mm 方脸、半对角线 ≈141 mm。**为什么用外接圆而不是方框**：法向只给出平面，
    // 给不出顶面自身的绕法向转角；用方框就必须知道这个转角，猜错会把真实顶点判掉。
    // 外接圆是"永远不会拒绝真实面内点"的唯一上界，代价是四个角会多收一点面外点
    // （最远到半边长的 1.41 倍，即 141 mm）。
    //
    // **内缩量不能扣在这里**：改造前是 (0.5*edge*sqrt2 - inset) = 121 mm，
    // 而真实顶点正好在 141 mm —— 直接把这四个角判成面外（9x9 网格实测 162 个
    // 真实点只收下 138 个）。face_edge_inset_m 只用于边沿像素的颜色污染说明，
    // 不参与几何上界；test 里有一条专门钉住"它不许再缩小这个界"。
    (void)config.face_edge_inset_m;
    const double radius_limit = std::max(0.0, config.face_edge_m * 0.5 * std::sqrt(2.0));
    if (samples.empty())
    {
      outcome.reason = "FACE_NO_SAMPLES";
      return outcome;
    }
    for (const ColoredPoint &sample : samples)
    {
      if (!std::isfinite(sample.point_base.x) || !std::isfinite(sample.point_base.y) ||
          !std::isfinite(sample.point_base.z))
      {
        continue;
      }
      const common::Vec3 offset = sample.point_base - face_centroid;
      const double to_plane = offset.dot(normal);
      if (std::fabs(to_plane) > config.face_plane_tolerance_m + kEpsilon)
      {
        continue; // 不在顶面平面上：背景、相邻塔、腕部自身
      }
      const common::Vec3 in_plane = offset - normal.scale(to_plane);
      if (in_plane.norm() > radius_limit + kEpsilon)
      {
        continue; // 恰好共面但落在顶面之外
      }
      ++outcome.face_points;
      outcome.max_in_plane_radius_m = std::max(outcome.max_in_plane_radius_m, in_plane.norm());
      if (sample.color == common::TeamColor::RED)
      {
        outcome.red_points.push_back(sample.point_base);
      }
      else if (sample.color == common::TeamColor::BLUE)
      {
        outcome.blue_points.push_back(sample.point_base);
      }
    }
    if (outcome.face_points < config.min_face_points)
    {
      outcome.reason = "FACE_TOO_FEW_POINTS";
      return outcome;
    }
    const int red = static_cast<int>(outcome.red_points.size());
    const int blue = static_cast<int>(outcome.blue_points.size());
    if (red < config.min_color_points || blue < config.min_color_points)
    {
      // 只有单色可观测：无法建立红→蓝方向，绝不猜。
      outcome.reason = "COLOR_POINTS_LOW";
      return outcome;
    }
    outcome.color_coverage =
        static_cast<double>(red + blue) / static_cast<double>(outcome.face_points);
    if (outcome.color_coverage < config.min_color_coverage)
    {
      outcome.reason = "COLOR_COVERAGE_LOW";
      return outcome;
    }
    outcome.ok = true;
    outcome.reason.clear();
    return outcome;
  }
} // namespace nvwa::perception
