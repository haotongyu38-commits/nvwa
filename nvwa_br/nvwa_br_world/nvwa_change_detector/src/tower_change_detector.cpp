#include "nvwa_change_detector/tower_change_detector.hpp"

#include <cmath>
#include <sstream>

namespace nvwa::world
{
namespace
{
double distance_m(
  const nvwa::tracking::Pose3d & lhs, const nvwa::tracking::Pose3d & rhs)
{
  double sum = 0.0;
  for (int axis = 0; axis < 3; ++axis) {
    const double delta = lhs.translation_m[static_cast<std::size_t>(axis)] -
      rhs.translation_m[static_cast<std::size_t>(axis)];
    sum += delta * delta;
  }
  return std::sqrt(sum);
}

bool usable(const nvwa::tracking::TowerObservation & observation, double confidence_min)
{
  return observation.valid && observation.confidence >= confidence_min;
}
}  // namespace

const char * to_string(Verdict verdict)
{
  switch (verdict) {
    case Verdict::kUnchanged:
      return "UNCHANGED";
    case Verdict::kChanged:
      return "CHANGED";
    case Verdict::kUnknown:
      return "UNKNOWN";
  }
  return "UNKNOWN";
}

ChangeReport compare_towers(
  const nvwa::tracking::TowerObservation & reference,
  const nvwa::tracking::TowerObservation & observed,
  const ChangeThresholds & thresholds)
{
  ChangeReport report;

  // 没有可靠参考 / 没有可靠观测：三项一律 UNKNOWN。
  // 这里最容易犯的错是"参考无效就当没变"，等于把未观测当成安全。
  if (!usable(reference, thresholds.confidence_min) ||
    !usable(observed, thresholds.confidence_min))
  {
    report.detail = !usable(reference, thresholds.confidence_min)
      ? "参考快照不可用：无法判定任何一项"
      : "当前观测不可用：无法判定任何一项";
    return report;
  }

  std::ostringstream detail;

  // 1) 结构：层数 + 颜色顺序
  if (reference.n_layers <= 0 || observed.n_layers <= 0 ||
    reference.color_order.empty() || observed.color_order.empty())
  {
    report.structure = Verdict::kUnknown;
    detail << "structure=UNKNOWN(层数/颜色顺序缺失) ";
  } else if (reference.n_layers != observed.n_layers ||
    reference.color_order != observed.color_order)
  {
    report.structure = Verdict::kChanged;
    detail << "structure=CHANGED(" << reference.color_order << "->" << observed.color_order
           << ",层数" << reference.n_layers << "->" << observed.n_layers << ") ";
  } else {
    report.structure = Verdict::kUnchanged;
    detail << "structure=UNCHANGED ";
  }

  // 2) 位置：平移距离 + 偏航（任一超阈值即 CHANGED）
  const double shifted_m = distance_m(reference.pose, observed.pose);
  const bool yaw_known = std::isfinite(reference.pose.yaw_rad) &&
    std::isfinite(observed.pose.yaw_rad);
  const double yaw_delta = yaw_known ? std::fabs(reference.pose.yaw_rad - observed.pose.yaw_rad)
                                     : 0.0;
  if (shifted_m > thresholds.position_m || (yaw_known && yaw_delta > thresholds.yaw_rad)) {
    report.position = Verdict::kChanged;
    detail << "position=CHANGED(位移" << shifted_m * 1000.0 << "mm,偏航" << yaw_delta
           << "rad) ";
  } else if (!yaw_known && shifted_m <= thresholds.position_m) {
    // 平移在死区内但偏航不可知：位置这一项只能是 UNKNOWN，不能报 UNCHANGED
    report.position = Verdict::kUnknown;
    detail << "position=UNKNOWN(偏航缺失) ";
  } else {
    report.position = Verdict::kUnchanged;
    detail << "position=UNCHANGED(位移" << shifted_m * 1000.0 << "mm) ";
  }

  // 3) 塔顶朝向
  if (reference.top_face.empty() || observed.top_face.empty()) {
    report.top_face = Verdict::kUnknown;
    detail << "top_face=UNKNOWN(朝向未观测) ";
  } else if (reference.top_face != observed.top_face) {
    report.top_face = Verdict::kChanged;
    detail << "top_face=CHANGED(" << reference.top_face << "->" << observed.top_face << ") ";
  } else {
    report.top_face = Verdict::kUnchanged;
    detail << "top_face=UNCHANGED ";
  }

  report.any_changed = report.structure == Verdict::kChanged ||
    report.position == Verdict::kChanged || report.top_face == Verdict::kChanged;
  report.all_known = report.structure != Verdict::kUnknown &&
    report.position != Verdict::kUnknown && report.top_face != Verdict::kUnknown;
  report.detail = detail.str();
  return report;
}
}  // namespace nvwa::world
