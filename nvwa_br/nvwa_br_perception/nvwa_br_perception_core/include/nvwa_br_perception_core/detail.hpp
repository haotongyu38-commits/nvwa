// 包内通用的小工具（**不属于对外 API 契约**，下游不要依赖这里的符号）。
//
// 为什么单独一个头文件：这些函数被两个以上模块用到（分位数给 O_box 的叠层判据、
// 均值/总体标准差给 ROI 离群点剔除、Vec3 -> 2D 点转换给最小外接矩形），
// 但它们的集合太小，不值得为每一个开一个模块。
//
// 放在 `detail` 命名空间而不是匿名 namespace，是因为它们要跨编译单元使用；
// 用注释而不是文件保护来提醒"这是内部工具"，避免下游误当公共契约。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace detail
{
inline double percentile(const std::vector<double> & values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  std::vector<double> sorted = values;
  std::sort(sorted.begin(), sorted.end());
  const double clamped = std::max(0.0, std::min(100.0, p));
  const double position = clamped / 100.0 * static_cast<double>(sorted.size() - 1);
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
  if (lower == upper) {
    return sorted[lower];
  }
  const double fraction = position - static_cast<double>(lower);
  return sorted[lower] * (1.0 - fraction) + sorted[upper] * fraction;
}

inline double mean(const std::vector<double> & values)
{
  if (values.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (const double value : values) {
    sum += value;
  }
  return sum / static_cast<double>(values.size());
}

inline double pstdev(const std::vector<double> & values)
{
  if (values.size() < 2) {
    return 0.0;
  }
  const double centre = mean(values);
  double squared = 0.0;
  for (const double value : values) {
    squared += (value - centre) * (value - centre);
  }
  return std::sqrt(squared / static_cast<double>(values.size()));
}

inline std::vector<nvwa::facts::geometry::Point2D> to_plane_points(
  const std::vector<nvwa::facts::Vec3> & points)
{
  std::vector<nvwa::facts::geometry::Point2D> planar;
  planar.reserve(points.size());
  for (const nvwa::facts::Vec3 & point : points) {
    planar.push_back(nvwa::facts::geometry::Point2D{{point.x, point.y}});
  }
  return planar;
}

inline nvwa::facts::Vec3 centroid(const std::vector<nvwa::facts::Vec3> & points)
{
  if (points.empty()) {
    return nvwa::facts::Vec3{};
  }
  nvwa::facts::Vec3 sum;
  for (const nvwa::facts::Vec3 & point : points) {
    sum = sum + point;
  }
  return sum.scale(1.0 / static_cast<double>(points.size()));
}

inline std::vector<nvwa::facts::Vec3> select_inliers(
  const std::vector<nvwa::facts::Vec3> & points,
  const std::vector<std::uint8_t> & mask)
{
  if (points.size() != mask.size()) {
    return {};
  }
  std::vector<nvwa::facts::Vec3> selected;
  selected.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (mask[index] != 0U) {
      selected.push_back(points[index]);
    }
  }
  return selected;
}

inline std::vector<nvwa::facts::Vec3> reject_inliers(
  const std::vector<nvwa::facts::Vec3> & points,
  const std::vector<std::uint8_t> & mask)
{
  if (points.size() != mask.size()) {
    return {};
  }
  std::vector<nvwa::facts::Vec3> kept;
  kept.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (mask[index] == 0U) {
      kept.push_back(points[index]);
    }
  }
  return kept;
}

inline int count_inliers(const std::vector<std::uint8_t> & mask)
{
  int count = 0;
  for (const std::uint8_t value : mask) {
    if (value != 0U) {
      ++count;
    }
  }
  return count;
}
}  // namespace detail
}  // namespace nvwa::perception
