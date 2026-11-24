#include "nvwa_facts/contracts.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nvwa::facts
{
std::string to_string(TruthValue value)
{
  switch (value) {
    case TruthValue::TRUE:
      return "TRUE";
    case TruthValue::FALSE:
      return "FALSE";
    case TruthValue::UNKNOWN:
      return "UNKNOWN";
  }
  // 走到这里说明枚举被写了非法值（memcpy/强转）。给 UNKNOWN 而不是抛异常：
  // 三值逻辑的默认回答就是"不知道"，让上层走重测分支比在日志里崩掉更安全。
  return "UNKNOWN";
}

std::string to_string(SourceLevel level)
{
  switch (level) {
    case SourceLevel::L0_ROI_3D:
      return "L0_ROI_3D";
    case SourceLevel::L1_2D_DEPTH:
      return "L1_2D_DEPTH";
    case SourceLevel::L2_SINGLE_3D:
      return "L2_SINGLE_3D";
    case SourceLevel::L3_PRIOR:
      return "L3_PRIOR";
  }
  return "L3_PRIOR";
}

std::string label(SourceLevel level)
{
  switch (level) {
    case SourceLevel::L0_ROI_3D:
      return "L0/ROI-3D";
    case SourceLevel::L1_2D_DEPTH:
      return "L1/2D+depth";
    case SourceLevel::L2_SINGLE_3D:
      return "L2/single-3D";
    case SourceLevel::L3_PRIOR:
      return "L3/prior";
  }
  return "L3/prior";
}

bool allows_precise_placement(SourceLevel level)
{
  return level == SourceLevel::L0_ROI_3D;
}

bool allows_grasp(SourceLevel level)
{
  // 等级是 IntEnum 语义：数值越小越可信，所以"足够好"就是 <= L1。
  return static_cast<int>(level) <= static_cast<int>(SourceLevel::L1_2D_DEPTH);
}

std::string UnknownReason::to_string() const
{
  return detail.empty() ? code : code + ": " + detail;
}

TruthValue ViewRequirement::observable(
  std::optional<double> view_angle_deg, int pixels, int visible_features) const
{
  if (!view_angle_deg.has_value() || !std::isfinite(*view_angle_deg)) {
    // "没测出视角"一律弃权。把这种情况当成 0 度会让 max_view_angle_deg 形同虚设。
    return TruthValue::UNKNOWN;
  }
  const double angle = *view_angle_deg;
  if (angle > max_view_angle_deg) {
    return TruthValue::UNKNOWN;
  }
  if (angle < min_view_angle_deg) {
    // 太"正"也不行：见 min_view_angle_deg 的说明（塔顶六面分类必须斜视）。
    return TruthValue::UNKNOWN;
  }
  if (pixels < min_pixels) {
    return TruthValue::UNKNOWN;
  }
  if (visible_features < min_visible_features) {
    return TruthValue::UNKNOWN;
  }
  return TruthValue::TRUE;
}

int ViewRequirement::min_pixels_at(
  double distance_m, double intrinsics_fx, double target_size_m) const
{
  if (distance_m <= 1e-6) {
    // 距离退化（TF 未就绪时常给 0）：返回"足够大"而不是让 double->int 溢出成未定义行为。
    return 1000000000;
  }
  const double value = intrinsics_fx * target_size_m / distance_m;
  if (!std::isfinite(value)) {
    return 0;
  }
  // 上限夹到 int 范围内，避免把 inf/超大值转 int 时的未定义行为。
  const double clamped = std::min(value, static_cast<double>(std::numeric_limits<int>::max()));
  return static_cast<int>(clamped);
}

FitQuality FitQuality::from_residual(double residual, double residual_limit, SourceLevel level)
{
  const double limit = std::max(residual_limit, 1e-9);
  const double ratio = std::max(0.0, residual) / limit;
  FitQuality quality;
  quality.residual = residual;
  quality.residual_limit = residual_limit;
  quality.confidence = std::exp(-(ratio * ratio));
  quality.source_level = level;
  return quality;
}

TruthValue FitQuality::accepted() const
{
  return residual <= residual_limit ? TruthValue::TRUE : TruthValue::FALSE;
}

FitQuality FitQuality::downgrade(SourceLevel level) const
{
  const int worst_rank = std::max(static_cast<int>(source_level), static_cast<int>(level));
  const SourceLevel worst = static_cast<SourceLevel>(worst_rank);
  FitQuality downgraded = *this;
  downgraded.source_level = worst;
  // 只有等级真的变差了才清零：调用方传进来的等级比当前更好时不奖励，
  // 但也不该把一条本来可信的事实打成 0 置信。
  if (worst != source_level) {
    downgraded.confidence = 0.0;
  }
  return downgraded;
}
}  // namespace nvwa::facts
