#include "nvwa_geometry/camera_model.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::geometry
{

namespace
{
Vec3 nan_vec() { return Vec3{kNaN, kNaN, kNaN}; }

bool finite3(const Vec3 & v)
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}
}  // namespace

Vec2 CameraModel::project(const Vec3 & point_cam, bool * valid) const
{
  const bool ok = finite3(point_cam) && point_cam.z() > 1e-9 && k.valid();
  if (valid != nullptr) {
    *valid = ok;
  }
  if (!ok) {
    return Vec2{kNaN, kNaN};
  }
  const double inv_z = 1.0 / point_cam.z();
  const double x = point_cam.x() * inv_z;
  const double y = point_cam.y() * inv_z;

  // 针孔 + 径向/切向畸变（只做正向投影；反投影走 ray()，见下）。
  double xd = x;
  double yd = y;
  if (k.distortion.size() >= 4) {
    const double k1 = k.distortion[0];
    const double k2 = k.distortion[1];
    const double p1 = k.distortion[2];
    const double p2 = k.distortion[3];
    const double k3 = k.distortion.size() > 4 ? k.distortion[4] : 0.0;
    const double r2 = x * x + y * y;
    const double r4 = r2 * r2;
    const double r6 = r4 * r2;
    const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
  }
  return Vec2{k.fx * xd + k.cx, k.fy * yd + k.cy};
}

Vec3 CameraModel::ray(double u, double v) const
{
  if (!k.valid()) {
    return nan_vec();
  }
  const Vec3 dir{(u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0};
  const double norm = dir.norm();
  if (!(norm > 1e-12)) {
    return nan_vec();
  }
  return dir / norm;
}

Vec3 CameraModel::unproject(double u, double v, double depth_z) const
{
  if (!k.valid() || !std::isfinite(depth_z) || depth_z <= 0.0) {
    return nan_vec();
  }
  // 注意：这里用**无畸变**的针孔反投影。Azure Kinect 出厂已做去畸变（深度对齐到
  // 彩色图），所以 distCoeffs 通常为空；如果哪天要处理有畸变的原始流，必须换成
  // 迭代去畸变，不能直接用这个公式（残差在边缘可达几厘米）。
  const double x = (u - k.cx) / k.fx * depth_z;
  const double y = (v - k.cy) / k.fy * depth_z;
  return Vec3{x, y, depth_z};
}

bool CameraModel::in_image(double u, double v, double margin) const
{
  return u >= margin && v >= margin && u <= (k.width - 1 - margin) && v <= (k.height - 1 - margin);
}

double CameraModel::pixel_fov_deg(double u, double v) const
{
  if (!k.valid()) {
    return kNaN;
  }
  const double du = (u - k.cx) / k.fx;
  const double dv = (v - k.cy) / k.fy;
  return std::atan(std::sqrt(du * du + dv * dv)) * 180.0 / M_PI;
}

double CameraModel::pixels_for_size(double size_m, double distance_m) const
{
  if (!k.valid() || !std::isfinite(size_m) || !std::isfinite(distance_m) || distance_m <= 0.0) {
    return 0.0;
  }
  return k.fx * size_m / distance_m;
}

GridDepthSampler::GridDepthSampler(int width, int height, std::vector<double> depth_m)
: width_(width), height_(height), depth_(std::move(depth_m))
{
  if (depth_.size() != static_cast<std::size_t>(std::max(0, width_ * height_))) {
    // 尺寸对不上就当成空图：宁可"没有深度"，也不要越界读到别人的数据。
    depth_.assign(static_cast<std::size_t>(std::max(0, width_ * height_)), 0.0);
  }
}

void GridDepthSampler::resize(int width, int height)
{
  width_ = std::max(0, width);
  height_ = std::max(0, height);
  depth_.assign(static_cast<std::size_t>(width_ * height_), 0.0);
}

void GridDepthSampler::set(int u, int v, double depth_m)
{
  if (in_range(u, v)) {
    depth_[static_cast<std::size_t>(v * width_ + u)] = depth_m;
  }
}

double GridDepthSampler::at(int u, int v) const
{
  if (!in_range(u, v)) {
    return 0.0;
  }
  return depth_[static_cast<std::size_t>(v * width_ + u)];
}

std::optional<double> GridDepthSampler::median_depth(double u, double v, int radius) const
{
  if (!valid() || !std::isfinite(u) || !std::isfinite(v)) {
    return std::nullopt;
  }
  const int cu = static_cast<int>(std::lround(u));
  const int cv = static_cast<int>(std::lround(v));
  const int r = std::max(0, radius);

  std::vector<double> samples;
  samples.reserve(static_cast<std::size_t>((2 * r + 1) * (2 * r + 1)));
  for (int dv = -r; dv <= r; ++dv) {
    for (int du = -r; du <= r; ++du) {
      const double value = at(cu + du, cv + dv);
      if (std::isfinite(value) && value > 0.0) {
        samples.push_back(value);
      }
    }
  }
  if (samples.empty()) {
    return std::nullopt;
  }
  const auto middle = samples.begin() + static_cast<std::ptrdiff_t>(samples.size() / 2);
  std::nth_element(samples.begin(), middle, samples.end());
  return *middle;
}

double GridDepthSampler::coverage(double u, double v, double half_size_px) const
{
  if (!valid() || !std::isfinite(u) || !std::isfinite(v) || !(half_size_px > 0.0)) {
    return 0.0;
  }
  const int u0 = std::max(0, static_cast<int>(std::floor(u - half_size_px)));
  const int u1 = std::min(width_ - 1, static_cast<int>(std::ceil(u + half_size_px)));
  const int v0 = std::max(0, static_cast<int>(std::floor(v - half_size_px)));
  const int v1 = std::min(height_ - 1, static_cast<int>(std::ceil(v + half_size_px)));
  if (u1 < u0 || v1 < v0) {
    return 0.0;
  }
  int total = 0;
  int valid_count = 0;
  for (int row = v0; row <= v1; ++row) {
    for (int col = u0; col <= u1; ++col) {
      const double value = at(col, row);
      ++total;
      if (std::isfinite(value) && value > 0.0) {
        ++valid_count;
      }
    }
  }
  return total > 0 ? static_cast<double>(valid_count) / static_cast<double>(total) : 0.0;
}

double GridDepthSampler::valid_ratio() const
{
  if (depth_.empty()) {
    return 0.0;
  }
  std::size_t valid_count = 0;
  for (double value : depth_) {
    if (std::isfinite(value) && value > 0.0) {
      ++valid_count;
    }
  }
  return static_cast<double>(valid_count) / static_cast<double>(depth_.size());
}

PixelBox PixelBox::from_center(Vec2 center, double half_size)
{
  PixelBox box;
  box.u_min = center.x() - half_size;
  box.v_min = center.y() - half_size;
  box.u_max = center.x() + half_size;
  box.v_max = center.y() + half_size;
  return box;
}

}  // namespace nvwa::geometry
