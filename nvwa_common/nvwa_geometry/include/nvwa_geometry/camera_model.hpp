// 相机模型与深度采样。
//
// 这一层的目标是让"像素 -> 三维"这条路只有**一种**走法，避免每个算子自己写一遍
// 内参除法（错一个符号就是几厘米的系统偏差）。
//
// 约定（与 ROS 光学系一致，不要改）：
//   x = 右, y = 下, z = 前（光轴）。深度图里的值是 z（米），不是斜距。
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace nvwa::geometry
{

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Iso3 = Eigen::Isometry3d;

inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Intrinsics {
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  // 径向/切向畸变：k1 k2 p1 p2 k3（OpenCV 顺序）。空 = 无畸变。
  std::vector<double> distortion;

  bool valid() const
  {
    return width > 0 && height > 0 && std::isfinite(fx) && std::isfinite(fy) && fx > 0.0 &&
           fy > 0.0;
  }
};

struct CameraModel {
  Intrinsics k;

  // 相机系 -> 像素。点在相机后方时返回 NaN（**不许**返回一个看起来正常的像素）。
  Vec2 project(const Vec3 & point_cam, bool * valid = nullptr) const;

  // 像素 -> 归一化方向（单位向量）。用于"这条射线打到哪个平面"。
  Vec3 ray(double u, double v) const;

  // 像素 + 深度(z) -> 相机系点。深度非法（<=0 或 NaN）返回 NaN 向量。
  Vec3 unproject(double u, double v, double depth_z) const;

  bool in_image(double u, double v, double margin = 0.0) const;

  // 该像素对应的水平/垂直视场角（度）。用于视角门控。
  double pixel_fov_deg(double u, double v) const;

  // 目标在距离 d 处大小时占据的像素边长。
  double pixels_for_size(double size_m, double distance_m) const;
};

// 深度采样接口：真实实现读 sensor_msgs::Image，测试用合成网格。
// 抽象它是为了让几何测试**不依赖相机**（AGENTS.md 第 8 节）。
class DepthSampler
{
public:
  virtual ~DepthSampler() = default;

  // 以 (u,v) 为中心、(2r+1)^2 窗口内的有效深度中位数（米）。窗口内没有有效值返回 nullopt。
  virtual std::optional<double> median_depth(double u, double v, int radius) const = 0;

  // 以 (u,v) 为中心 ±half_size_px 的方形窗口里，有效深度像素占比 [0,1]。
  virtual double coverage(double u, double v, double half_size_px) const = 0;

  virtual bool valid() const = 0;
};

// 网格深度图（行优先，单位米；<=0 或 NaN 视为无效）。
class GridDepthSampler : public DepthSampler
{
public:
  GridDepthSampler() = default;
  GridDepthSampler(int width, int height, std::vector<double> depth_m);

  void resize(int width, int height);
  void set(int u, int v, double depth_m);
  double at(int u, int v) const;
  int width() const { return width_; }
  int height() const { return height_; }

  std::optional<double> median_depth(double u, double v, int radius) const override;
  double coverage(double u, double v, double half_size_px) const override;
  bool valid() const override { return width_ > 0 && height_ > 0; }

  // 统计：有效像素比例（整幅）。真实 Azure Kinect 在深色/远处会大面积丢深度，
  // 这个数字要进健康检查，不能只看"有没有图"。
  double valid_ratio() const;

private:
  bool in_range(int u, int v) const
  {
    return u >= 0 && v >= 0 && u < width_ && v < height_;
  }

  int width_ = 0;
  int height_ = 0;
  std::vector<double> depth_;
};

// 图像上的一个 2D 框（像素），用于 ROI 统计。
struct PixelBox {
  double u_min = kNaN;
  double v_min = kNaN;
  double u_max = kNaN;
  double v_max = kNaN;

  bool valid() const { return std::isfinite(u_min) && std::isfinite(v_max) && u_max >= u_min; }
  double width() const { return u_max - u_min; }
  double height() const { return v_max - v_min; }
  double area() const { return valid() ? width() * height() : 0.0; }
  Vec2 center() const { return Vec2{0.5 * (u_min + u_max), 0.5 * (v_min + v_max)}; }
  static PixelBox from_center(Vec2 center, double half_size);
};

}  // namespace nvwa::geometry
