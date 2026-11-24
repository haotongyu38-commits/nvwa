#include "nvwa_facts/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <tuple>

namespace nvwa::facts
{
namespace geometry
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

Point2D rotate_2d(const Point2D & point, double angle)
{
  const double cosine = std::cos(angle);
  const double sine = std::sin(angle);
  return {{point[0] * cosine - point[1] * sine, point[0] * sine + point[1] * cosine}};
}

double median_of(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  const std::size_t middle = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle), values.end());
  const double upper = values[middle];
  if (values.size() % 2 == 1) {
    return upper;
  }
  const double lower =
    *std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle));
  return (lower + upper) / 2.0;
}

bool solve_linear_system(
  std::vector<std::vector<double>> matrix, std::vector<double> rhs, std::vector<double> * solution)
{
  const std::size_t n = rhs.size();
  for (std::size_t column = 0; column < n; ++column) {
    std::size_t pivot = column;
    double best = std::abs(matrix[column][column]);
    for (std::size_t row = column + 1; row < n; ++row) {
      if (std::abs(matrix[row][column]) > best) {
        best = std::abs(matrix[row][column]);
        pivot = row;
      }
    }
    if (!(best > 1e-14)) {
      // 主元接近 0：三点共线/四点共面/重复点。返回 false 让调用方判退化，
      // 而不是得到一个把圆心送到无穷远的"解"。
      return false;
    }
    if (pivot != column) {
      std::swap(matrix[pivot], matrix[column]);
      std::swap(rhs[pivot], rhs[column]);
    }
    for (std::size_t row = column + 1; row < n; ++row) {
      const double factor = matrix[row][column] / matrix[column][column];
      if (factor == 0.0) {
        continue;
      }
      for (std::size_t k = column; k < n; ++k) {
        matrix[row][k] -= factor * matrix[column][k];
      }
      rhs[row] -= factor * rhs[column];
    }
  }
  solution->assign(n, 0.0);
  for (std::size_t index = n; index-- > 0;) {
    double sum = rhs[index];
    for (std::size_t k = index + 1; k < n; ++k) {
      sum -= matrix[index][k] * (*solution)[k];
    }
    (*solution)[index] = sum / matrix[index][index];
  }
  return true;
}

bool solve_least_squares(
  const std::vector<std::vector<double>> & rows, const std::vector<double> & rhs,
  std::vector<double> * solution)
{
  if (rows.empty()) {
    return false;
  }
  const std::size_t n = rows.front().size();
  std::vector<std::vector<double>> normal(n, std::vector<double>(n, 0.0));
  std::vector<double> target(n, 0.0);
  for (std::size_t row = 0; row < rows.size(); ++row) {
    for (std::size_t i = 0; i < n; ++i) {
      target[i] += rows[row][i] * rhs[row];
      for (std::size_t j = 0; j < n; ++j) {
        normal[i][j] += rows[row][i] * rows[row][j];
      }
    }
  }
  return solve_linear_system(normal, target, solution);
}

void sample_indices(
  std::vector<std::size_t> * pool, std::size_t k, std::size_t * out, std::mt19937 * rng)
{
  const std::size_t n = pool->size();
  for (std::size_t i = 0; i < k; ++i) {
    std::uniform_int_distribution<std::size_t> distribution(i, n - 1);
    const std::size_t picked = distribution(*rng);
    std::swap((*pool)[i], (*pool)[picked]);
    out[i] = (*pool)[i];
  }
}

std::size_t count_inliers(
  const std::vector<Vec3> & points, double threshold, std::function<double(const Vec3 &)> distance,
  std::vector<std::uint8_t> * mask)
{
  mask->assign(points.size(), 0);
  std::size_t count = 0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (distance(points[index]) <= threshold) {
      (*mask)[index] = 1;
      ++count;
    }
  }
  return count;
}

std::vector<Vec3> select_inliers(const std::vector<Vec3> & points, const std::vector<std::uint8_t> & mask)
{
  std::vector<Vec3> selected;
  selected.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (mask[index] != 0) {
      selected.push_back(points[index]);
    }
  }
  return selected;
}
}  // namespace

// ---------------------------------------------------------------------------
// 2D 轮廓
// ---------------------------------------------------------------------------
std::vector<Point2D> convex_hull_2d(const std::vector<Point2D> & points)
{
  std::set<std::pair<double, double>> unique;
  for (const Point2D & point : points) {
    unique.insert({point[0], point[1]});
  }
  std::vector<Point2D> ordered;
  ordered.reserve(unique.size());
  for (const auto & point : unique) {
    ordered.push_back({{point.first, point.second}});
  }
  if (ordered.size() <= 2) {
    return ordered;
  }

  const auto cross = [](const Point2D & origin, const Point2D & first, const Point2D & second) {
      return (first[0] - origin[0]) * (second[1] - origin[1]) -
             (first[1] - origin[1]) * (second[0] - origin[0]);
    };

  std::vector<Point2D> lower;
  for (const Point2D & point : ordered) {
    while (lower.size() >= 2 && cross(lower[lower.size() - 2], lower.back(), point) <= 0.0) {
      lower.pop_back();
    }
    lower.push_back(point);
  }
  std::vector<Point2D> upper;
  for (auto iterator = ordered.rbegin(); iterator != ordered.rend(); ++iterator) {
    while (upper.size() >= 2 && cross(upper[upper.size() - 2], upper.back(), *iterator) <= 0.0) {
      upper.pop_back();
    }
    upper.push_back(*iterator);
  }
  // 两条链各自的首尾点重复，各去掉最后一个。
  std::vector<Point2D> hull;
  hull.reserve(lower.size() + upper.size());
  for (std::size_t index = 0; index + 1 < lower.size(); ++index) {
    hull.push_back(lower[index]);
  }
  for (std::size_t index = 0; index + 1 < upper.size(); ++index) {
    hull.push_back(upper[index]);
  }
  return hull;
}

double MinAreaRect::long_edge() const
{
  return std::max(length, width);
}

double MinAreaRect::short_edge() const
{
  return std::min(length, width);
}

MinAreaRect minimum_area_rect(const std::vector<Point2D> & points)
{
  const std::vector<Point2D> hull = convex_hull_2d(points);
  if (hull.size() < 3) {
    MinAreaRect degenerate;
    if (hull.empty()) {
      return degenerate;
    }
    double min_x = hull[0][0];
    double max_x = hull[0][0];
    double min_y = hull[0][1];
    double max_y = hull[0][1];
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const Point2D & point : hull) {
      min_x = std::min(min_x, point[0]);
      max_x = std::max(max_x, point[0]);
      min_y = std::min(min_y, point[1]);
      max_y = std::max(max_y, point[1]);
      sum_x += point[0];
      sum_y += point[1];
    }
    const double count = static_cast<double>(hull.size());
    degenerate.center = {{sum_x / count, sum_y / count}};
    degenerate.length = max_x - min_x;
    degenerate.width = max_y - min_y;
    degenerate.yaw = 0.0;
    degenerate.area = degenerate.length * degenerate.width;
    return degenerate;
  }

  MinAreaRect best;
  bool has_best = false;
  for (std::size_t index = 0; index < hull.size(); ++index) {
    const Point2D & start = hull[index];
    const Point2D & end = hull[(index + 1) % hull.size()];
    const double edge_x = end[0] - start[0];
    const double edge_y = end[1] - start[1];
    if (std::sqrt(edge_x * edge_x + edge_y * edge_y) < 1e-9) {
      continue;
    }
    const double yaw = std::atan2(edge_y, edge_x);
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const Point2D & point : hull) {
      const Point2D local = rotate_2d(point, -yaw);
      min_x = std::min(min_x, local[0]);
      max_x = std::max(max_x, local[0]);
      min_y = std::min(min_y, local[1]);
      max_y = std::max(max_y, local[1]);
    }
    const double length = max_x - min_x;
    const double width = max_y - min_y;
    const Point2D centre_local{{(max_x + min_x) / 2.0, (max_y + min_y) / 2.0}};
    const Point2D centre = rotate_2d(centre_local, yaw);
    MinAreaRect candidate;
    candidate.center = centre;
    candidate.length = length;
    candidate.width = width;
    candidate.yaw = yaw;
    candidate.area = length * width;
    if (!has_best || candidate.area < best.area) {
      best = candidate;
      has_best = true;
    }
  }
  return best;
}

// ---------------------------------------------------------------------------
// 平面
// ---------------------------------------------------------------------------
double Plane::distance(const Vec3 & point) const
{
  return normal.dot(point) + offset;
}

Vec3 Plane::project(const Vec3 & point) const
{
  return point - normal * distance(point);
}

Plane Plane::flip() const
{
  return Plane{Vec3(-normal.x, -normal.y, -normal.z), -offset};
}

std::pair<Plane, double> fit_plane_pca(const std::vector<Vec3> & points)
{
  if (points.size() < 3) {
    // 退化：没有平面。返回"朝上、过原点、残差无穷大"的哨兵值，
    // 让调用方的 rms 门限必然失败，而不是拿到一个看似合理的平面。
    return {Plane{Vec3(0.0, 0.0, 1.0), 0.0}, std::numeric_limits<double>::infinity()};
  }
  Vec3 centroid;
  for (const Vec3 & point : points) {
    centroid = centroid + point;
  }
  centroid = centroid.scale(1.0 / static_cast<double>(points.size()));

  Matrix3 scatter{};
  for (const Vec3 & point : points) {
    const Vec3 delta = point - centroid;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        scatter[static_cast<std::size_t>(row)][static_cast<std::size_t>(column)] +=
          delta[static_cast<std::size_t>(row)] * delta[static_cast<std::size_t>(column)];
      }
    }
  }
  std::array<double, 3> values{};
  Matrix3 vectors{};
  symmetric_eigen_3x3(scatter, &values, &vectors);
  Vec3 normal{
    vectors[0][0], vectors[1][0], vectors[2][0]};  // 最小特征值对应的列
  if (normal.z < 0.0) {
    normal = normal.scale(-1.0);
  }
  normal = normal.normalized();
  const double offset = -normal.dot(centroid);

  double squared = 0.0;
  for (const Vec3 & point : points) {
    const double residual = normal.dot(point) + offset;
    squared += residual * residual;
  }
  const double rms = std::sqrt(squared / static_cast<double>(points.size()));
  return {Plane{normal, offset}, rms};
}

PlaneFit fit_plane_ransac(
  const std::vector<Vec3> & points, double distance_threshold, int max_iterations,
  std::optional<Vec3> normal_hint, double max_angle_deg, double min_inlier_ratio, unsigned int seed)
{
  PlaneFit result;
  result.inliers.assign(points.size(), 0);
  result.rms = std::numeric_limits<double>::infinity();
  if (points.size() < 3) {
    return result;
  }

  std::mt19937 rng(seed);
  std::vector<std::size_t> pool(points.size());
  for (std::size_t index = 0; index < pool.size(); ++index) {
    pool[index] = index;
  }
  const Vec3 hint = normal_hint.has_value() ? normal_hint->normalized() : Vec3(0.0, 0.0, 1.0);
  const double cos_max = std::cos(max_angle_deg * kPi / 180.0);

  std::vector<std::uint8_t> best_mask(points.size(), 0);
  std::size_t best_count = 0;
  const int iterations = std::min(
    max_iterations, std::max(12, static_cast<int>(points.size()) * 2));
  std::size_t sample[3] = {0, 0, 0};
  for (int iteration = 0; iteration < iterations; ++iteration) {
    sample_indices(&pool, 3, sample, &rng);
    const Vec3 & first = points[sample[0]];
    const Vec3 & second = points[sample[1]];
    const Vec3 & third = points[sample[2]];
    Vec3 normal = (second - first).cross(third - first);
    const double length = normal.norm();
    if (length < 1e-8) {
      continue;  // 三点共线：这个样本解不出平面
    }
    normal = normal.scale(1.0 / length);
    if (normal.dot(hint) < cos_max) {
      continue;  // 法向先验：与重力反向不够接近就跳过（墙角/侧壁不该被当成地面）
    }
    const double offset = -normal.dot(first);
    std::vector<std::uint8_t> mask;
    const std::size_t count = count_inliers(
      points, distance_threshold,
      [&normal, offset](const Vec3 & point) {
        return std::abs(normal.dot(point) + offset);
      },
      &mask);
    if (count > best_count) {
      best_count = count;
      best_mask = mask;
    }
  }

  const std::size_t required = std::max(
    static_cast<std::size_t>(3),
    static_cast<std::size_t>(static_cast<double>(points.size()) * min_inlier_ratio));
  if (best_count < required) {
    return result;
  }

  // 关键一步：用**内点重拟合**，而不是沿用 RANSAC 抽样的三点平面。
  const std::vector<Vec3> inliers = select_inliers(points, best_mask);
  const std::pair<Plane, double> refined = fit_plane_pca(inliers);
  double squared = 0.0;
  for (const Vec3 & point : inliers) {
    const double residual = refined.first.normal.dot(point) + refined.first.offset;
    squared += residual * residual;
  }
  result.plane = refined.first;
  result.inliers = best_mask;
  result.rms = std::sqrt(squared / static_cast<double>(inliers.size()));
  return result;
}

// ---------------------------------------------------------------------------
// 圆
// ---------------------------------------------------------------------------
std::optional<Circle2D> fit_circle_2d(const std::vector<Vec3> & points)
{
  if (points.size() < 3) {
    return std::nullopt;
  }
  std::vector<std::vector<double>> rows;
  std::vector<double> rhs;
  std::vector<double> zs;
  rows.reserve(points.size());
  rhs.reserve(points.size());
  zs.reserve(points.size());
  for (const Vec3 & point : points) {
    rows.push_back({2.0 * point.x, 2.0 * point.y, 1.0});
    rhs.push_back(point.x * point.x + point.y * point.y);
    zs.push_back(point.z);
  }
  std::vector<double> solution;
  if (!solve_least_squares(rows, rhs, &solution)) {
    return std::nullopt;
  }
  const double centre_x = solution[0];
  const double centre_y = solution[1];
  const double offset = solution[2];
  const double radius = std::sqrt(std::max(0.0, offset + centre_x * centre_x + centre_y * centre_y));
  double squared = 0.0;
  for (const Vec3 & point : points) {
    const double distance = std::hypot(point.x - centre_x, point.y - centre_y);
    squared += (distance - radius) * (distance - radius);
  }
  Circle2D circle;
  circle.center = Vec3(centre_x, centre_y, median_of(zs));
  circle.radius = radius;
  circle.rms = std::sqrt(squared / static_cast<double>(points.size()));
  return circle;
}

CircleFit fit_circle_ransac(
  const std::vector<Vec3> & points, double radius_prior, double radius_tolerance,
  double distance_threshold, int max_iterations, double min_inlier_ratio, unsigned int seed)
{
  CircleFit result;
  result.inliers.assign(points.size(), 0);
  if (points.size() < 3) {
    return result;
  }

  std::mt19937 rng(seed);
  std::vector<std::size_t> pool(points.size());
  for (std::size_t index = 0; index < pool.size(); ++index) {
    pool[index] = index;
  }
  std::vector<std::uint8_t> best_mask(points.size(), 0);
  std::size_t best_count = 0;
  const int iterations = std::min(
    max_iterations, std::max(30, static_cast<int>(points.size()) * 3));
  std::size_t sample[3] = {0, 0, 0};
  for (int iteration = 0; iteration < iterations; ++iteration) {
    sample_indices(&pool, 3, sample, &rng);
    const std::vector<Vec3> subset{
      points[sample[0]], points[sample[1]], points[sample[2]]};
    const std::optional<Circle2D> candidate = fit_circle_2d(subset);
    if (!candidate.has_value()) {
      continue;
    }
    if (std::abs(candidate->radius - radius_prior) > radius_tolerance * 3.0) {
      continue;  // 半径先验筛选：明显不是孔口的圆直接丢
    }
    std::vector<std::uint8_t> mask;
    const std::size_t count = count_inliers(
      points, distance_threshold,
      [&candidate](const Vec3 & point) {
        return std::abs(
          std::hypot(point.x - candidate->center.x, point.y - candidate->center.y) -
          candidate->radius);
      },
      &mask);
    if (count > best_count) {
      best_count = count;
      best_mask = mask;
    }
  }

  const std::size_t required = std::max(
    static_cast<std::size_t>(6),
    static_cast<std::size_t>(static_cast<double>(points.size()) * min_inlier_ratio));
  if (best_count < required) {
    return result;
  }
  const std::optional<Circle2D> refined = fit_circle_2d(select_inliers(points, best_mask));
  if (!refined.has_value()) {
    return result;
  }
  result.circle = refined;
  result.inliers = best_mask;
  return result;
}

// ---------------------------------------------------------------------------
// 球
// ---------------------------------------------------------------------------
std::optional<SphereSolution> fit_sphere_lsq(const std::vector<Vec3> & points)
{
  if (points.size() < 4) {
    return std::nullopt;
  }
  std::vector<std::vector<double>> rows;
  std::vector<double> rhs;
  rows.reserve(points.size());
  rhs.reserve(points.size());
  for (const Vec3 & point : points) {
    rows.push_back({2.0 * point.x, 2.0 * point.y, 2.0 * point.z, 1.0});
    rhs.push_back(point.x * point.x + point.y * point.y + point.z * point.z);
  }
  std::vector<double> solution;
  if (!solve_least_squares(rows, rhs, &solution)) {
    return std::nullopt;
  }
  const double centre_x = solution[0];
  const double centre_y = solution[1];
  const double centre_z = solution[2];
  const double offset = solution[3];
  const double radius = std::sqrt(
    std::max(0.0, offset + centre_x * centre_x + centre_y * centre_y + centre_z * centre_z));
  const Vec3 centre{centre_x, centre_y, centre_z};
  double squared = 0.0;
  for (const Vec3 & point : points) {
    const double residual = std::abs((point - centre).norm() - radius);
    squared += residual * residual;
  }
  SphereSolution result;
  result.center = centre;
  result.radius = radius;
  result.rms = std::sqrt(squared / static_cast<double>(points.size()));
  return result;
}

SphereFit fit_sphere_ransac(
  const std::vector<Vec3> & points, double radius_prior, double radius_tolerance,
  int max_iterations, double min_inlier_ratio, unsigned int seed)
{
  SphereFit result;
  result.inliers.assign(points.size(), 0);
  if (points.size() < 4) {
    return result;
  }

  std::mt19937 rng(seed);
  std::vector<std::size_t> pool(points.size());
  for (std::size_t index = 0; index < pool.size(); ++index) {
    pool[index] = index;
  }
  // 球面内点的距离门限：半径容差的 3 倍，但不低于 6 mm（D435i 在 1 m 处的深度噪声就有
  // 2-3 mm，门限压得更紧会只剩零星内点，半径反而算不准）。
  const double threshold = std::max(radius_tolerance * 3.0, 0.006);
  std::vector<std::uint8_t> best_mask(points.size(), 0);
  std::size_t best_count = 0;
  const int iterations = std::min(
    max_iterations, std::max(40, static_cast<int>(points.size()) * 2));
  std::size_t sample[4] = {0, 0, 0, 0};
  for (int iteration = 0; iteration < iterations; ++iteration) {
    sample_indices(&pool, 4, sample, &rng);
    const std::vector<Vec3> subset{
      points[sample[0]], points[sample[1]], points[sample[2]], points[sample[3]]};
    const std::optional<SphereSolution> candidate = fit_sphere_lsq(subset);
    if (!candidate.has_value()) {
      continue;
    }
    if (std::abs(candidate->radius - radius_prior) > radius_tolerance * 4.0) {
      continue;  // 半径先验：四点解出的球必须已经接近直径 200
    }
    std::vector<std::uint8_t> mask;
    const std::size_t count = count_inliers(
      points, threshold,
      [&candidate](const Vec3 & point) {
        return std::abs((point - candidate->center).norm() - candidate->radius);
      },
      &mask);
    if (count > best_count) {
      best_count = count;
      best_mask = mask;
    }
  }

  const std::size_t required = std::max(
    static_cast<std::size_t>(8),
    static_cast<std::size_t>(static_cast<double>(points.size()) * min_inlier_ratio));
  if (best_count < required) {
    return result;
  }
  const std::vector<Vec3> inliers = select_inliers(points, best_mask);
  const std::optional<SphereSolution> refined = fit_sphere_lsq(inliers);
  if (!refined.has_value()) {
    return result;
  }
  Sphere sphere;
  sphere.center = refined->center;
  sphere.radius = refined->radius;
  sphere.inlier_ratio = static_cast<double>(best_count) / static_cast<double>(points.size());
  sphere.rms = refined->rms;
  result.sphere = sphere;
  result.inliers = best_mask;
  return result;
}

// ---------------------------------------------------------------------------
// 直线与垂直度
// ---------------------------------------------------------------------------
Line3D fit_line_3d(const std::vector<Vec3> & points)
{
  Line3D line;
  if (points.size() < 2) {
    return line;
  }
  Vec3 centroid;
  for (const Vec3 & point : points) {
    centroid = centroid + point;
  }
  centroid = centroid.scale(1.0 / static_cast<double>(points.size()));

  Matrix3 scatter{};
  for (const Vec3 & point : points) {
    const Vec3 delta = point - centroid;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        scatter[static_cast<std::size_t>(row)][static_cast<std::size_t>(column)] +=
          delta[static_cast<std::size_t>(row)] * delta[static_cast<std::size_t>(column)];
      }
    }
  }
  std::array<double, 3> values{};
  Matrix3 vectors{};
  symmetric_eigen_3x3(scatter, &values, &vectors);
  Vec3 direction{vectors[0][2], vectors[1][2], vectors[2][2]};  // 最大特征值对应的列
  if (direction.z < 0.0) {
    direction = direction.scale(-1.0);
  }
  line.point = centroid;
  line.direction = direction.normalized();
  return line;
}

double verticality_deg(const std::vector<Vec3> & points)
{
  if (points.size() < 2) {
    // 单层（或没有层）时无法测塔轴。返回 0 只是占位，调用方必须把
    // verticality_valid 置 false —— 把"测不出"报成"很直"会让倾斜塔被当成合格塔。
    return 0.0;
  }
  const Line3D line = fit_line_3d(points);
  return line.direction.angle_to_deg(Vec3(0.0, 0.0, 1.0));
}

// ---------------------------------------------------------------------------
// 旋转与降采样
// ---------------------------------------------------------------------------
Vec3 rotate_about_axis(const Vec3 & vector, const Vec3 & axis, double angle_deg)
{
  const Vec3 unit = axis.normalized();
  if (unit.norm() < 0.5) {
    // 旋转轴退化：返回原向量。给出一个"没转"的结果比给出 NaN 更好定位
    // （NaN 会沿残差一路污染到评分）。
    return vector;
  }
  const double theta = angle_deg * kPi / 180.0;
  const double cosine = std::cos(theta);
  const double sine = std::sin(theta);
  return vector * cosine + unit.cross(vector) * sine + unit * (unit.dot(vector) * (1.0 - cosine));
}

std::vector<Vec3> voxel_downsample(const std::vector<Vec3> & points, double size)
{
  if (!(size > 0.0) || points.empty()) {
    return points;
  }
  std::map<std::array<long long, 3>, std::size_t> index_of;
  std::vector<Vec3> sums;
  std::vector<double> counts;
  for (const Vec3 & point : points) {
    const std::array<long long, 3> key{{
      static_cast<long long>(std::floor(point.x / size)),
      static_cast<long long>(std::floor(point.y / size)),
      static_cast<long long>(std::floor(point.z / size))}};
    const auto insertion = index_of.emplace(key, sums.size());
    if (insertion.second) {
      sums.push_back(point);
      counts.push_back(1.0);
    } else {
      const std::size_t index = insertion.first->second;
      sums[index] = sums[index] + point;
      counts[index] += 1.0;
    }
  }
  std::vector<Vec3> centroids;
  centroids.reserve(sums.size());
  for (std::size_t index = 0; index < sums.size(); ++index) {
    centroids.push_back(sums[index].scale(1.0 / counts[index]));
  }
  return centroids;
}

// ---------------------------------------------------------------------------
// 3x3 线性代数
// ---------------------------------------------------------------------------
void symmetric_eigen_3x3(
  const Matrix3 & matrix, std::array<double, 3> * values, Matrix3 * vectors)
{
  Matrix3 a = matrix;
  Matrix3 v{};
  v[0][0] = 1.0;
  v[1][1] = 1.0;
  v[2][2] = 1.0;

  // Jacobi 旋转：反复把最大非对角元消到 0。3x3 收敛极快（一般 <10 轮），
  // 而且比三次方程解析解更抗病态（例如两个特征值几乎相等时）。
  for (int sweep = 0; sweep < 60; ++sweep) {
    const double off_diagonal = std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]);
    if (off_diagonal < 1e-18) {
      break;
    }
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        const double apq = a[static_cast<std::size_t>(p)][static_cast<std::size_t>(q)];
        if (std::abs(apq) < 1e-18) {
          continue;
        }
        const double app = a[static_cast<std::size_t>(p)][static_cast<std::size_t>(p)];
        const double aqq = a[static_cast<std::size_t>(q)][static_cast<std::size_t>(q)];
        const double theta = (aqq - app) / (2.0 * apq);
        const double sign = theta >= 0.0 ? 1.0 : -1.0;
        const double t = sign / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
        const double cosine = 1.0 / std::sqrt(t * t + 1.0);
        const double sine = t * cosine;

        a[static_cast<std::size_t>(p)][static_cast<std::size_t>(p)] =
          cosine * cosine * app - 2.0 * sine * cosine * apq + sine * sine * aqq;
        a[static_cast<std::size_t>(q)][static_cast<std::size_t>(q)] =
          sine * sine * app + 2.0 * sine * cosine * apq + cosine * cosine * aqq;
        a[static_cast<std::size_t>(p)][static_cast<std::size_t>(q)] = 0.0;
        a[static_cast<std::size_t>(q)][static_cast<std::size_t>(p)] = 0.0;
        for (int k = 0; k < 3; ++k) {
          if (k == p || k == q) {
            continue;
          }
          const double akp = a[static_cast<std::size_t>(k)][static_cast<std::size_t>(p)];
          const double akq = a[static_cast<std::size_t>(k)][static_cast<std::size_t>(q)];
          a[static_cast<std::size_t>(k)][static_cast<std::size_t>(p)] = cosine * akp - sine * akq;
          a[static_cast<std::size_t>(p)][static_cast<std::size_t>(k)] = cosine * akp - sine * akq;
          a[static_cast<std::size_t>(k)][static_cast<std::size_t>(q)] = sine * akp + cosine * akq;
          a[static_cast<std::size_t>(q)][static_cast<std::size_t>(k)] = sine * akp + cosine * akq;
        }
        for (int k = 0; k < 3; ++k) {
          const double vkp = v[static_cast<std::size_t>(k)][static_cast<std::size_t>(p)];
          const double vkq = v[static_cast<std::size_t>(k)][static_cast<std::size_t>(q)];
          v[static_cast<std::size_t>(k)][static_cast<std::size_t>(p)] = cosine * vkp - sine * vkq;
          v[static_cast<std::size_t>(k)][static_cast<std::size_t>(q)] = sine * vkp + cosine * vkq;
        }
      }
    }
  }

  std::array<double, 3> diagonal{{a[0][0], a[1][1], a[2][2]}};
  // 升序排序（选择排序，3 个元素），同时交换特征向量列。
  for (std::size_t i = 0; i < 3; ++i) {
    std::size_t smallest = i;
    for (std::size_t j = i + 1; j < 3; ++j) {
      if (diagonal[j] < diagonal[smallest]) {
        smallest = j;
      }
    }
    if (smallest != i) {
      std::swap(diagonal[i], diagonal[smallest]);
      for (std::size_t row = 0; row < 3; ++row) {
        std::swap(v[row][i], v[row][smallest]);
      }
    }
  }
  // 符号归一：让每个特征向量绝对值最大的分量为正。这样同一份数据两次分解
  // 得到完全相同的向量，避免"法向在相邻两帧反号"导致的翻转方案抖动。
  for (std::size_t column = 0; column < 3; ++column) {
    std::size_t dominant = 0;
    for (std::size_t row = 1; row < 3; ++row) {
      if (std::abs(v[row][column]) > std::abs(v[dominant][column])) {
        dominant = row;
      }
    }
    if (v[dominant][column] < 0.0) {
      for (std::size_t row = 0; row < 3; ++row) {
        v[row][column] = -v[row][column];
      }
    }
  }
  *values = diagonal;
  *vectors = v;
}

double determinant(const Matrix3 & matrix)
{
  return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
         matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
         matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
}

Matrix3 nearest_rotation(const Matrix3 & matrix)
{
  // M^T M 对称半正定 -> 特征分解得右奇异向量 V 与奇异值 S（升序）。
  Matrix3 mtm{};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      double sum = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        sum += matrix[k][i] * matrix[k][j];
      }
      mtm[i][j] = sum;
    }
  }
  std::array<double, 3> values{};
  Matrix3 vectors{};
  symmetric_eigen_3x3(mtm, &values, &vectors);

  std::array<Vec3, 3> left;
  std::array<bool, 3> valid{{false, false, false}};
  for (std::size_t column = 0; column < 3; ++column) {
    const double singularity = std::sqrt(std::max(0.0, values[column]));
    const Vec3 right{vectors[0][column], vectors[1][column], vectors[2][column]};
    if (!(singularity > 1e-9)) {
      continue;
    }
    std::array<double, 3> image{{0.0, 0.0, 0.0}};
    for (std::size_t row = 0; row < 3; ++row) {
      double sum = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        sum += matrix[row][k] * right[k];
      }
      image[row] = sum / singularity;
    }
    left[column] = Vec3(image[0], image[1], image[2]).normalized();
    valid[column] = true;
  }

  // 奇异值退化的列（例如矩阵已含镜像分量）：用另两列叉乘补齐，保证 U 正交。
  for (std::size_t column = 0; column < 3; ++column) {
    if (valid[column]) {
      continue;
    }
    const std::size_t first = (column + 1) % 3;
    const std::size_t second = (column + 2) % 3;
    if (!valid[first] || !valid[second]) {
      continue;
    }
    left[column] = left[first].cross(left[second]).normalized();
    valid[column] = true;
  }

  // R = sum_i u_i * v_i^T（外积累加）。
  Matrix3 rotation{};
  for (std::size_t column = 0; column < 3; ++column) {
    const Vec3 right{vectors[0][column], vectors[1][column], vectors[2][column]};
    for (std::size_t row = 0; row < 3; ++row) {
      rotation[row][0] += left[column][row] * right[0];
      rotation[row][1] += left[column][row] * right[1];
      rotation[row][2] += left[column][row] * right[2];
    }
  }

  if (determinant(rotation) < 0.0) {
    // 防止镜像解：把最小奇异值方向对应的左向量取反后重算（SVD 投影的标准做法）。
    // 不做这一步的话 det=-1，用它变换点云会得到手性相反的位姿，
    // 表现为"夹爪总是镜像偏 100 mm 且越叠越离谱"。
    left[0] = left[0].scale(-1.0);
    rotation = Matrix3{};
    for (std::size_t column = 0; column < 3; ++column) {
      const Vec3 right{vectors[0][column], vectors[1][column], vectors[2][column]};
      for (std::size_t row = 0; row < 3; ++row) {
        rotation[row][0] += left[column][row] * right[0];
        rotation[row][1] += left[column][row] * right[1];
        rotation[row][2] += left[column][row] * right[2];
      }
    }
  }
  return rotation;
}
}  // namespace geometry
}  // namespace nvwa::facts
