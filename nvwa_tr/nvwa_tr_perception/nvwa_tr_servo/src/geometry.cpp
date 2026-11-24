#include "nvwa_tr_servo/geometry.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::servo
{
int Letterbox::resized_w() const
{
  return static_cast<int>(std::lround(src_w * scale_x));
}

int Letterbox::resized_h() const
{
  return static_cast<int>(std::lround(src_h * scale_y));
}

Letterbox make_letterbox(int src_w, int src_h, int dst_w, int dst_h)
{
  Letterbox box;
  box.src_w = src_w;
  box.src_h = src_h;
  box.dst_w = dst_w;
  box.dst_h = dst_h;
  if (src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0) {
    return box;
  }
  // 保持长宽比：短边补边。r 取两边比例中较小的那个，保证整幅图都能塞进网络输入。
  const double r = std::min(
    static_cast<double>(dst_w) / static_cast<double>(src_w),
    static_cast<double>(dst_h) / static_cast<double>(src_h));
  // 与 Ultralytics 的 LetterBox(auto=False, center=True) 一致：先四舍五入到整数像素，
  // 再按整数像素居中补边（它的 half-pad 也是取整的）。
  const int new_w = static_cast<int>(std::lround(src_w * r));
  const int new_h = static_cast<int>(std::lround(src_h * r));
  box.pad_x = static_cast<double>(static_cast<int>(std::lround((dst_w - new_w) / 2.0 - 0.1)));
  box.pad_y = static_cast<double>(static_cast<int>(std::lround((dst_h - new_h) / 2.0 - 0.1)));
  // 缩放比例按**实际取整后**的尺寸反算，而不是用 r：
  // new_w 可能被 round 掉半个像素，用 r 会让反向映射系统偏 0.5 px。
  box.scale_x = static_cast<double>(new_w) / static_cast<double>(src_w);
  box.scale_y = static_cast<double>(new_h) / static_cast<double>(src_h);
  return box;
}

Point2 unletterbox(const Point2 & point, const Letterbox & box)
{
  if (box.scale_x <= 0.0 || box.scale_y <= 0.0) {
    return point;
  }
  return Point2{(point.x - box.pad_x) / box.scale_x, (point.y - box.pad_y) / box.scale_y};
}

Point2 letterbox(const Point2 & point, const Letterbox & box)
{
  return Point2{point.x * box.scale_x + box.pad_x, point.y * box.scale_y + box.pad_y};
}

BBoxPx unletterbox(const BBoxPx & box_px, const Letterbox & box)
{
  if (box.scale_x <= 0.0 || box.scale_y <= 0.0) {
    return box_px;
  }
  const Point2 tl = unletterbox(Point2{box_px.x1, box_px.y1}, box);
  const Point2 br = unletterbox(Point2{box_px.x2, box_px.y2}, box);
  BBoxPx out;
  out.x1 = tl.x;
  out.y1 = tl.y;
  out.x2 = br.x;
  out.y2 = br.y;
  return out;
}

std::array<Point2, 4> corners_of(const BBoxPx & box_px)
{
  // 固定顺序：左上、右上、右下、左下。顺序固定后消费方可以按下标取，
  // 不需要再写"判断哪个是左上"的启发式（那类代码在目标倒置时会翻转）。
  return {
    Point2{box_px.x1, box_px.y1},
    Point2{box_px.x2, box_px.y1},
    Point2{box_px.x2, box_px.y2},
    Point2{box_px.x1, box_px.y2},
  };
}

Point2 diagonal_intersection(const std::array<Point2, 4> & corners)
{
  // 对角线 p0->p2 与 p1->p3 的交点。对矩形两者交于中心；
  // 对四边形（透视/倒置）交点仍是"视觉中心"，比取四点平均更抗单点跳变。
  const Point2 p0 = corners[0];
  const Point2 p1 = corners[1];
  const Point2 p2 = corners[2];
  const Point2 p3 = corners[3];

  const double a1 = p2.y - p0.y;
  const double b1 = p0.x - p2.x;
  const double c1 = a1 * p0.x + b1 * p0.y;

  const double a2 = p3.y - p1.y;
  const double b2 = p1.x - p3.x;
  const double c2 = a2 * p1.x + b2 * p1.y;

  const double det = a1 * b2 - a2 * b1;
  if (std::fabs(det) < 1e-9) {
    // 退化（两条对角线平行：四点共线或重合）-> 退回四点平均，保证不产生 inf
    return Point2{
      (p0.x + p1.x + p2.x + p3.x) / 4.0,
      (p0.y + p1.y + p2.y + p3.y) / 4.0};
  }
  return Point2{(b2 * c1 - b1 * c2) / det, (a1 * c2 - a2 * c1) / det};
}

AlignmentSample solve_alignment(
  const BBoxPx & box_px, const Intrinsics & k, double logo_width_m, double min_width_px)
{
  AlignmentSample sample;
  sample.corners = corners_of(box_px);
  sample.center = diagonal_intersection(sample.corners);
  sample.width_px = box_px.width();
  sample.height_px = box_px.height();

  // 像素差：右/下为正。cx/cy 无效时（内参还没收到）直接给 0，
  // 让上层看到的是 "dx=0" 而不是 "dx=NaN" 引发的连锁判断。
  if (k.valid()) {
    sample.dx_px = sample.center.x - k.cx;
    sample.dy_px = sample.center.y - k.cy;
    sample.yaw_err_rad = std::atan(sample.dx_px / k.fx);
    sample.pitch_err_rad = std::atan(sample.dy_px / k.fy);
  }

  // 距离：z = fx * W / w_px（针孔 + 正对假设）。侧视会高估距离，
  // 所以这个量只用于"粗接近"，精对位仍然靠角度闭环。
  if (k.valid() && logo_width_m > 0.0 && sample.width_px >= min_width_px && min_width_px > 0.0) {
    sample.range_m = k.fx * logo_width_m / sample.width_px;
  }
  return sample;
}
}  // namespace nvwa::servo
