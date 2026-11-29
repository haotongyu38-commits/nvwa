// 几何换算：letterbox 映射、四角点 -> 中心、像素差 -> 视线角、像素宽 -> 距离。
//
// 这一层是整条伺服的**度量层**：PID 拿到的是这里算出的角度，而不是像素。
// 用角度而不是像素的理由很具体：同样的 10 px 误差，在 1 m 处代表 0.7°，
// 在 3 m 处只代表 0.24°。直接对像素做 PID，远处会过冲、近处会迟钝，
// 而且换个镜头（fx 变了）就得重新调参。
#pragma once

#include <array>
#include <cmath>
#include <limits>

namespace meic_vision_servo
{
struct Intrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  int width = 0;
  int height = 0;

  bool valid() const
  {
    return std::isfinite(fx) && std::isfinite(fy) && fx > 1.0 && fy > 1.0 &&
           width > 0 && height > 0;
  }
};

struct Point2
{
  double x = 0.0;
  double y = 0.0;
};

struct BBoxPx
{
  double x1 = 0.0;
  double y1 = 0.0;
  double x2 = 0.0;
  double y2 = 0.0;

  double width() const { return x2 - x1; }
  double height() const { return y2 - y1; }
  double area() const { return width() * height(); }
  bool valid() const { return width() > 0.0 && height() > 0.0; }
};

struct Letterbox
{
  double scale_x = 1.0;
  double scale_y = 1.0;
  double pad_x = 0.0;
  double pad_y = 0.0;
  int src_w = 0;
  int src_h = 0;
  int dst_w = 0;
  int dst_h = 0;

  int resized_w() const;
  int resized_h() const;
};

Letterbox make_letterbox(int src_w, int src_h, int dst_w, int dst_h);

Point2 unletterbox(const Point2 & point, const Letterbox & box);
Point2 letterbox(const Point2 & point, const Letterbox & box);
BBoxPx unletterbox(const BBoxPx & box_px, const Letterbox & box);

struct AlignmentSample
{
  std::array<Point2, 4> corners{};
  Point2 center{};
  double width_px = 0.0;
  double height_px = 0.0;
  double dx_px = 0.0;
  double dy_px = 0.0;
  double yaw_err_rad = 0.0;
  double pitch_err_rad = 0.0;
  double range_m = std::numeric_limits<double>::quiet_NaN();
};

std::array<Point2, 4> corners_of(const BBoxPx & box_px);

Point2 diagonal_intersection(const std::array<Point2, 4> & corners);

AlignmentSample solve_alignment(
  const BBoxPx & box_px, const Intrinsics & k, double logo_width_m, double min_width_px);
}  // namespace meic_vision_servo
