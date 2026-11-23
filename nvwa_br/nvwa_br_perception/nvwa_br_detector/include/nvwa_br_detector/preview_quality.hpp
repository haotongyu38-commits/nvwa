#pragma once
// W1-R7.4: Read-only camera preview evidence policy; NO robot facts.
// This intentionally does not change 350/200 formal classification tolerances.
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace nvwa::detector {
namespace preview_quality {

enum class Reject {
  NONE, NOT_MEASURED, NONFINITE_SIZE, NOT_BLOCK_LIKE_SIZE,
  TOO_LITTLE_COLOR_SUPPORT, TOO_FEW_POINTS, EXCESSIVE_DEPTH_SPAN
};

struct Evidence {
  bool measured = false;
  double long_m = 0.0;
  double short_m = 0.0;
  double outside_color_ratio = 1.0;
  double depth_span_m = 0.0;
  std::size_t grown_pixels = 0;
};

// Conservative GUI-only filter for candidate target previews.
// It is NOT a cuboid classifier, track confirmation or grasp authorization.
// Kept intentionally separate from formal robot facts and V3 tolerances.
inline Reject assess(const Evidence & v) {
  if (!v.measured) return Reject::NOT_MEASURED;
  if (!std::isfinite(v.long_m) || !std::isfinite(v.short_m) ||
      !std::isfinite(v.outside_color_ratio) || !std::isfinite(v.depth_span_m))
    return Reject::NONFINITE_SIZE;
  // Loose bounds across 200/350 mm objects (not classification tolerances).
  // Partial faces can fail this rule: show as PARTIAL in diagnostics, not LOCKED.
  if (v.long_m < 0.16 || v.long_m > 0.50 ||
      v.short_m < 0.12 || v.short_m > 0.50 || v.short_m > v.long_m)
    return Reject::NOT_BLOCK_LIKE_SIZE;
  // P0-1：颜色支持度是一等**身份**判据，不是可有可无的软阈值。
  // 真机实测（红色 350 方块在正前方，camera_only_preview 开启）：
  //   真方块    outside_color_ratio = 0.051  -> 95% 像素是红的
  //   桌面反光  outside_color_ratio = 0.406  -> 41% 像素根本不是红的
  //   背景杂物  0.600 / 0.773
  // 原来 0.75 的门等于没设，反光片靠"平面正交"被判 OK 并抢走预览目标，
  // 黄色框因此画在方块下沿的桌面上。0.20 让真方块留下、反光与杂物一律出局。
  // 注意：这个门只决定"能不能当预览目标"，不参与 350/200 正式分类。
  if (v.outside_color_ratio < 0.0 || v.outside_color_ratio > 0.20)
    return Reject::TOO_LITTLE_COLOR_SUPPORT;
  if (v.grown_pixels < 500) return Reject::TOO_FEW_POINTS;
  if (v.depth_span_m < 0.0 || v.depth_span_m > 0.40)
    return Reject::EXCESSIVE_DEPTH_SPAN;
  return Reject::NONE;
}

inline const char * reason_name(Reject reason) {
  switch (reason) {
    case Reject::NONE: return "PREVIEW_PLAUSIBLE";
    case Reject::NOT_MEASURED: return "PREVIEW_NOT_MEASURED";
    case Reject::NONFINITE_SIZE: return "PREVIEW_NONFINITE";
    case Reject::NOT_BLOCK_LIKE_SIZE: return "PREVIEW_NOT_BLOCK_LIKE_SIZE";
    case Reject::TOO_LITTLE_COLOR_SUPPORT: return "PREVIEW_LOW_COLOR_SUPPORT";
    case Reject::TOO_FEW_POINTS: return "PREVIEW_TOO_FEW_POINTS";
    case Reject::EXCESSIVE_DEPTH_SPAN: return "PREVIEW_EXCESSIVE_DEPTH_SPAN";
  }
  return "PREVIEW_UNKNOWN";
}

inline bool same_capture(double a, double b) {
  return std::isfinite(a) && std::isfinite(b) && a > 0.0 && b > 0.0 &&
         std::fabs(a - b) <= 1e-6;
}
inline bool rgbd_pair(double rgb, double depth, double tolerance_s = 0.060) {
  return std::isfinite(rgb) && std::isfinite(depth) && rgb > 0.0 && depth > 0.0 &&
         std::fabs(rgb - depth) <= tolerance_s + 1e-9;
}

} // namespace preview_quality
} // namespace nvwa::detector
