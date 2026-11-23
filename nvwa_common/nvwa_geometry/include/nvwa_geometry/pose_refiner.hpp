// 位姿精修：把"能解"变成"解得稳"。
//
// 分工：
//   * PnP 负责**解算**（多解、二义性）；
//   * 本文件负责在给定初始位姿后，用重投影残差做 Gauss-Newton 精修，
//     并用 Huber 权抑制一个被遮挡角点带来的偏置。
//
// 为什么不用 OpenCV 的 SOLVEPNP_ITERATIVE 一把梭：那个接口只会给你一个解，
// 而这里的调用方需要"每个候选解都精修一遍再比较"，并且要拿到逐点残差去做深度证伪。
#pragma once

#include <array>
#include <vector>

#include "nvwa_geometry/camera_model.hpp"
#include "nvwa_geometry/cuboid_model.hpp"

namespace nvwa::geometry
{

struct Keypoint2D {
  int idx = 0;          // 0..7，物体系角点编号
  double u = kNaN;
  double v = kNaN;
  // 0 = 不可见（不参与求解）；1 = 遮挡但可由刚体约束推出；2 = 清晰可见
  std::uint8_t visibility = 0;

  bool usable() const { return visibility >= 1; }
  // 权重：v=1 的点是"推出来的"，它有可能和真值一起错，不能和 v=2 等权。
  double weight(double weight_v1 = 0.5) const
  {
    if (visibility >= 2) {
      return 1.0;
    }
    if (visibility == 1) {
      return weight_v1;
    }
    return 0.0;
  }
};

struct RefineOptions {
  int max_iterations = 20;
  double step_tolerance = 1e-9;
  // Huber 阈值（像素）：超过它的残差按线性增长，避免一个飞点把位姿拽走。
  double huber_delta_px = 2.0;
  double weight_v1 = 0.5;
};

struct RefineResult {
  bool ok = false;
  Iso3 pose_cam_from_object = Iso3::Identity();
  double weighted_rms_px = kNaN;
  double max_abs_residual_px = kNaN;
  int iterations = 0;
  int used_points = 0;
};

// 逐点重投影残差（像素，未加权）。out 与 used 顺序一致。
std::vector<double> reprojection_residuals(
  const std::array<Vec3, kNumCorners> & object_corners, const std::vector<Keypoint2D> & observed,
  const CameraModel & camera, const Iso3 & pose_cam_from_object);

double weighted_rms_px(
  const std::array<Vec3, kNumCorners> & object_corners, const std::vector<Keypoint2D> & observed,
  const CameraModel & camera, const Iso3 & pose_cam_from_object, double weight_v1 = 0.5);

// 用 (u,v) 点到投影点的误差做 6 自由度 Gauss-Newton（左乘 se(3) 增量）。
RefineResult refine_pose(
  const std::array<Vec3, kNumCorners> & object_corners, const std::vector<Keypoint2D> & observed,
  const CameraModel & camera, const Iso3 & initial_pose,
  const RefineOptions & options = RefineOptions{});

// 位姿等价判定：用于候选解去重（旋转 < 2°、平移 < 2 mm 视为同一个解）。
bool poses_equivalent(
  const Iso3 & a, const Iso3 & b, double rotation_tolerance_deg = 2.0,
  double translation_tolerance_m = 0.002);

// 从相机系朝上的位姿里取俯视 yaw（弧度）。
// 只在物体基本竖直（倾斜 < ~15°）时有意义；倾斜量单独用 tilt_deg 返回。
double yaw_from_pose(const Iso3 & pose_cam_from_object);
double tilt_deg_from_pose(const Iso3 & pose_cam_from_object);

}  // namespace nvwa::geometry
