#include "nvwa_br_perception_core/top_orientation.hpp"

#include <algorithm>
#include <cmath>

#include "nvwa_facts/geometry.hpp"

namespace nvwa::perception
{
  namespace
  {
    common::Vec3 centroid_of(const std::vector<common::Vec3> &points)
    {
      if (points.empty())
      {
        return common::Vec3{};
      }
      common::Vec3 sum;
      for (const common::Vec3 &point : points)
      {
        sum = sum + point;
      }
      return sum.scale(1.0 / static_cast<double>(points.size()));
    }
  } // namespace

  std::optional<common::Vec3> estimate_red_blue_direction(
      const std::vector<common::Vec3> &red_points,
      const std::vector<common::Vec3> &blue_points,
      const common::config::TopOrientationConfig &config)
  {
    if (red_points.empty() || blue_points.empty())
    {
      return std::nullopt;
    }
    const common::Vec3 red_center = centroid_of(red_points);
    const common::Vec3 blue_center = centroid_of(blue_points);
    const common::Vec3 delta = blue_center - red_center; // 红→蓝
    const double separation = delta.norm();
    if (separation < config.min_red_blue_separation_m)
    {
      return std::nullopt; // 红蓝质心过近，无法区分两侧
    }
    // 取水平分量：纯色面是竖直的，其法向必为水平，红→蓝方向在水平面内才有意义。
    // 俯仰视角下若红→蓝方向几乎竖直（水平投影过短），该方向不可用。
    const common::Vec3 horizontal = delta.horizontal();
    const double horizontal_norm = horizontal.norm();
    if (horizontal_norm < config.min_horizontal_projection * separation)
    {
      return std::nullopt; // 方向退化（俯仰视角）
    }
    return horizontal.scale(1.0 / horizontal_norm);
  }

  common::TopOrientation infer_top_orientation(
      const common::Vec3 &mixed_face_normal,
      const std::optional<common::Vec3> &red_blue_direction,
      const common::config::TopOrientationConfig &config,
      std::optional<common::TeamColor> target_color)
  {
    common::TopOrientation orientation;
    orientation.up_face = common::UpFace::MIXED;

    if (!red_blue_direction.has_value())
    {
      orientation.reason = "RED_BLUE_UNOBSERVABLE";
      return orientation;
    }
    // 未实物校验拓扑：纯红面法向与红→蓝方向的符号未知，**禁止推断**。
    if (config.pure_red_normal_sign == 0)
    {
      orientation.mixed_face_red_direction_3d = *red_blue_direction;
      orientation.reason = "TOPOLOGY_UNCALIBRATED";
      return orientation;
    }
    if (config.pure_red_normal_sign != 1 && config.pure_red_normal_sign != -1)
    {
      orientation.reason = "TOPOLOGY_INVALID_SIGN";
      return orientation;
    }

    const common::Vec3 red_blue = *red_blue_direction;
    // 纯红面法向 = sign * 红→蓝方向；纯蓝面为其对面。
    const common::Vec3 red_normal = red_blue.scale(static_cast<double>(config.pure_red_normal_sign));
    const common::Vec3 blue_normal = red_normal.scale(-1.0);

    orientation.mixed_face_red_direction_3d = red_blue;
    orientation.red_pure_normal = red_normal;
    orientation.blue_pure_normal = blue_normal;
    orientation.orientation_valid = true;
    // 置信度：红蓝质心分离度足够 + 方向水平分量足够。这里用"红→蓝方向与混色面法向的
    // 夹角"近似：混色面朝上（法向≈+Z）时，红→蓝方向应近水平（与 +Z 夹角≈90°）。
    const double horizontal_quality =
        std::fabs(red_blue.dot(common::Z_AXIS)); // 越接近 0 越好
    orientation.confidence = std::max(0.0, 1.0 - horizontal_quality);

    // 翻转方案：把目标纯色面法向（水平）绕水平轴转 +90° 到 +Z。
    // 符号极易写错，故与 O_top 的 plan_flip 同样用 Rodrigues 回代自检。
    const common::TeamColor wanted = target_color.value_or(common::TeamColor::RED);
    const common::Vec3 source_normal =
        (wanted == common::TeamColor::BLUE) ? blue_normal : red_normal;
    const std::array<common::Vec3, 2> candidates{{source_normal.cross(common::Z_AXIS), common::Z_AXIS.cross(source_normal)}};
    for (const common::Vec3 &axis : candidates)
    {
      if (axis.norm() < 1e-6)
      {
        continue;
      }
      const common::Vec3 unit_axis = axis.normalized();
      const common::Vec3 rotated =
          common::geometry::rotate_about_axis(source_normal, unit_axis, 90.0);
      if (rotated.angle_to_deg(common::Z_AXIS) <= config.flip_tolerance_deg)
      {
        orientation.flip_plan_valid = true;
        orientation.flip_axis = unit_axis;
        orientation.flip_angle_deg = 90.0;
        return orientation;
      }
    }
    // 两个候选轴都对不上（纯色面法向不水平等异常）-> 不给翻转方案。
    orientation.flip_plan_valid = false;
    orientation.reason = "FLIP_PLAN_INVALID";
    return orientation;
  }
} // namespace nvwa::perception
