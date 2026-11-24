#include "nvwa_tr_servo/logo_model.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace nvwa::servo
{
namespace
{
struct P2
{
  double x = 0.0;
  double y = 0.0;
};

double cross(const P2 & origin, const P2 & a, const P2 & b)
{
  return (a.x - origin.x) * (b.y - origin.y) - (a.y - origin.y) * (b.x - origin.x);
}

double hull_area(std::vector<P2> points)
{
  if (points.size() < 3) {
    return 0.0;
  }
  std::sort(
    points.begin(), points.end(), [](const P2 & a, const P2 & b) {
      if (a.x != b.x) { return a.x < b.x; }
      return a.y < b.y;
    });

  std::vector<P2> hull;
  hull.reserve(points.size() * 2);
  for (int pass = 0; pass < 2; ++pass) {
    const std::size_t base = hull.size();
    for (std::size_t i = 0; i < points.size(); ++i) {
      const P2 & point = points[pass == 0 ? i : points.size() - 1 - i];
      while (hull.size() >= base + 2 &&
        cross(hull[hull.size() - 2], hull[hull.size() - 1], point) <= 0.0)
      {
        hull.pop_back();
      }
      hull.push_back(point);
    }
    hull.pop_back();  // 每趟的最后一个点是下一趟的起点
  }
  if (hull.size() < 3) {
    return 0.0;
  }
  double area = 0.0;
  for (std::size_t i = 0; i < hull.size(); ++i) {
    const P2 & a = hull[i];
    const P2 & b = hull[(i + 1) % hull.size()];
    area += a.x * b.y - b.x * a.y;
  }
  return std::fabs(area) * 0.5;
}
}  // namespace

bool build_logo_model(
  const std::vector<LogoLandmark> & landmarks, int reference_id, const LogoModelConfig & config,
  LogoModel & out, std::string & error)
{
  out = LogoModel{};
  error.clear();

  const int minimum_points = 4;  // 平面 PnP（IPPE）的最少对应点
  if (static_cast<int>(landmarks.size()) < minimum_points) {
    error = "logo 关键点只有 " + std::to_string(landmarks.size()) + " 个，平面 PnP 至少需要 " +
      std::to_string(minimum_points) + " 个";
    return false;
  }
  if (config.expected_keypoints > 0 &&
    static_cast<int>(landmarks.size()) != config.expected_keypoints)
  {
    error = "logo 关键点数 " + std::to_string(landmarks.size()) + " 与配置的 expected_keypoints " +
      std::to_string(config.expected_keypoints) + " 不符（必须与训练时 kpt_shape 一致）";
    return false;
  }

  std::set<int> seen;
  for (const LogoLandmark & item : landmarks) {
    if (item.id < 0 || item.id >= static_cast<int>(landmarks.size())) {
      error = "logo 关键点 id " + std::to_string(item.id) + " 超出 [0, " +
        std::to_string(landmarks.size()) + ")";
      return false;
    }
    if (!seen.insert(item.id).second) {
      error = "logo 关键点 id " + std::to_string(item.id) + " 重复";
      return false;
    }
    if (!std::isfinite(item.x_m) || !std::isfinite(item.y_m)) {
      error = "logo 关键点 " + std::to_string(item.id) + " 坐标非有限值";
      return false;
    }
  }

  // 按 id 排序，使下标 == id。这样"模型输出的第 k 个点"与"模型的第 k 个点"是同一个人。
  out.landmarks = landmarks;
  std::sort(
    out.landmarks.begin(), out.landmarks.end(),
    [](const LogoLandmark & a, const LogoLandmark & b) { return a.id < b.id; });
  for (std::size_t i = 0; i < out.landmarks.size(); ++i) {
    if (out.landmarks[i].id != static_cast<int>(i)) {
      error = "logo 关键点 id 必须从 0 开始连续：" + std::to_string(i) + " 处是 " +
        std::to_string(out.landmarks[i].id);
      return false;
    }
  }

  // 尺寸与退化
  double span = 0.0;
  std::vector<P2> hull_points;
  hull_points.reserve(out.landmarks.size());
  for (std::size_t i = 0; i < out.landmarks.size(); ++i) {
    hull_points.push_back(P2{out.landmarks[i].x_m, out.landmarks[i].y_m});
    for (std::size_t j = i + 1; j < out.landmarks.size(); ++j) {
      const double dx = out.landmarks[i].x_m - out.landmarks[j].x_m;
      const double dy = out.landmarks[i].y_m - out.landmarks[j].y_m;
      span = std::max(span, std::hypot(dx, dy));
    }
  }
  out.span_m = span;
  out.hull_area_m2 = hull_area(hull_points);

  // 参考点
  if (reference_id >= 0) {
    if (reference_id >= static_cast<int>(out.landmarks.size())) {
      error = "logo reference_id " + std::to_string(reference_id) + " 超出关键点范围";
      return false;
    }
    out.reference_id = reference_id;
    out.reference_x_m = out.landmarks[static_cast<std::size_t>(reference_id)].x_m;
    out.reference_y_m = out.landmarks[static_cast<std::size_t>(reference_id)].y_m;
  } else {
    out.reference_id = -1;
    out.reference_x_m = std::numeric_limits<double>::quiet_NaN();
    out.reference_y_m = std::numeric_limits<double>::quiet_NaN();
  }

  // 能不能测距 —— 注意这是"结构合法但不具备能力"，**不是**配置错误
  if (out.hull_area_m2 < config.min_hull_area_m2) {
    out.metric_ready = false;
    out.reason = "DEGENERATE_MODEL";
    return true;
  }
  if (!(span >= config.min_span_m)) {
    // span 为 0 或 NaN 都走这里：尺寸没填，或所有点填成同一个坐标
    out.metric_ready = false;
    out.reason = "METRIC_SIZE_MISSING";
    return true;
  }
  if (out.reference_id < 0) {
    // 能测距，但没有固定参考点 → 水平误差只能用 bbox 中心（不推荐，但允许）
    out.metric_ready = true;
    out.reason = "NO_REFERENCE";
    return true;
  }

  out.metric_ready = true;
  out.reason.clear();
  return true;
}
}  // namespace nvwa::servo
