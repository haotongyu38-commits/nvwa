// Logo 位姿估计：真实角点 + solvePnP。
//
// 为什么"bbox 四角绝对不能用于 PnP"
// -----------------------------------
// YOLO 的 bbox 是**轴对齐**矩形，其四角是 (min_u,min_v)(max_u,min_v)(max_u,max_v)(min_u,max_v)，
// 不是 Logo 真实投影角点。拿它们做 solvePnP 得到的 rvec/tvec 与真实位姿无关 ——
// 对 bbox 硬做 PnP 的典型后果是"看起来有个姿态，其实和 Logo 朝向差 90° 且随视角漂移"。
//
// 正确的输入是**四个按顺序对应的真实物理角点**：印刷 Logo 若没有明确角点，就贴
// AprilTag / 矩形标签，或在有足够平面几何特征时用别的位姿估计。角点顺序固定为
// 左上、右上、右下、左下（与 OpenCV 的 SOLVEPNP_IPPE_SQUARE 方形约定一致）。
//
// 失败语义：PnP 求解失败 / 重投影误差超限 / 角点不构成有效方形 → valid=false，
// 调用方回退到"方位估计"（yaw + 距离），**绝不硬做 PnP**。
#pragma once

#include <array>
#include <limits>

#include <opencv2/core.hpp>

#include "nvwa_tr_servo/geometry.hpp"

namespace nvwa::servo
{
struct LogoPoseResult
{
  double x_m = std::numeric_limits<double>::quiet_NaN();
  double y_m = std::numeric_limits<double>::quiet_NaN();
  double z_m = std::numeric_limits<double>::quiet_NaN();
  double yaw_rad = 0.0;
  double reprojection_error_px = std::numeric_limits<double>::quiet_NaN();
  bool valid = false;
  std::string reason;
};

LogoPoseResult solve_logo_pnp(
  const std::array<Point2, 4> & corners_px, double edge_m, const Intrinsics & k,
  const cv::Mat & dist_coeffs, double max_reprojection_error_px);

LogoPoseResult bearing_only_pose(
  const BBoxPx & box_px, const Intrinsics & k, double logo_width_m, double min_width_px);
}  // namespace nvwa::servo
