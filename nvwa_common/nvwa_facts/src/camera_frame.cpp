#include "nvwa_facts/camera_frame.hpp"

#include <cmath>
#include <limits>

namespace nvwa::facts {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool finite_vec(const Vec3 & value)
{
  return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

Matrix3 mat_mul(const Matrix3 & a, const Matrix3 & b)
{
  Matrix3 out{};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      out[row][column] = a[row][0] * b[0][column] + a[row][1] * b[1][column] +
                         a[row][2] * b[2][column];
    }
  }
  return out;
}

Vec3 mat_vec(const Matrix3 & m, const Vec3 & v)
{
  return Vec3{
    m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
    m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
    m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}

bool matrix_finite(const Matrix3 & m)
{
  for (const auto & row : m) {
    for (double value : row) {
      if (!std::isfinite(value)) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

const char * to_string(ExtrinsicSource source)
{
  switch (source) {
    case ExtrinsicSource::TF_RUNTIME:
      return "tf";
    case ExtrinsicSource::MEASURED_STATIC:
      return "static";
    case ExtrinsicSource::NONE:
    default:
      return "none";
  }
}

Matrix3 nominal_optical_to_base_rotation()
{
  // 列向量 = 光轴系各轴在车体系下的像：
  //   x_cam(右) -> (0,-1,0)   y_cam(下) -> (0,0,-1)   z_cam(前) -> (1,0,0)
  return Matrix3{{
    {0.0, 0.0, 1.0},
    {-1.0, 0.0, 0.0},
    {0.0, -1.0, 0.0},
  }};
}

bool CameraExtrinsic::usable() const
{
  if (!measured) {
    return false;
  }
  if (source == ExtrinsicSource::NONE) {
    return false;
  }
  // 外参必须可追溯：没有来源信息的外参不可信
  if (origin.empty()) {
    return false;
  }
  if (!finite_vec(base_from_camera_m)) {
    return false;
  }
  return std::isfinite(roll_rad) && std::isfinite(pitch_rad) && std::isfinite(yaw_rad);
}

tf::Transform CameraExtrinsic::base_from_camera() const
{
  if (!usable()) {
    return tf::Transform::identity();
  }
  // R = Rz(yaw)·Ry(pitch)·Rx(roll) · R_nominal
  const tf::Transform offset = tf::Transform::from_rpy({0.0, 0.0, 0.0}, roll_rad, pitch_rad, yaw_rad);
  tf::Transform result;
  result.translation = base_from_camera_m;
  result.rotation = mat_mul(offset.rotation, nominal_optical_to_base_rotation());
  return result;
}

CameraExtrinsic make_static_extrinsic(
  const Vec3 & base_from_camera_m, double roll_rad, double pitch_rad, double yaw_rad,
  std::string origin)
{
  CameraExtrinsic extrinsic;
  extrinsic.measured = true;
  extrinsic.base_from_camera_m = base_from_camera_m;
  extrinsic.roll_rad = roll_rad;
  extrinsic.pitch_rad = pitch_rad;
  extrinsic.yaw_rad = yaw_rad;
  extrinsic.source = ExtrinsicSource::MEASURED_STATIC;
  extrinsic.origin = std::move(origin);
  return extrinsic;
}

Vec3 camera_point_to_base(const Vec3 & point_camera, const CameraExtrinsic & extrinsic)
{
  if (!extrinsic.usable() || !finite_vec(point_camera)) {
    return Vec3{kNaN, kNaN, kNaN};
  }
  return extrinsic.base_from_camera().apply(point_camera);
}

bool camera_rotation_to_base(
  const Matrix3 & rotation_camera_logo, const CameraExtrinsic & extrinsic,
  Matrix3 & rotation_base_logo)
{
  if (!extrinsic.usable() || !matrix_finite(rotation_camera_logo)) {
    return false;
  }
  rotation_base_logo = mat_mul(extrinsic.base_from_camera().rotation, rotation_camera_logo);
  return matrix_finite(rotation_base_logo);
}

double heading_about_z(const Matrix3 & rotation, bool * ill_defined)
{
  if (ill_defined != nullptr) {
    *ill_defined = true;
  }
  if (!matrix_finite(rotation)) {
    return kNaN;
  }
  // 目标 x 轴 = 旋转矩阵第一列
  const Vec3 x_axis{rotation[0][0], rotation[1][0], rotation[2][0]};
  const double norm = std::sqrt(x_axis.x * x_axis.x + x_axis.y * x_axis.y + x_axis.z * x_axis.z);
  if (!(norm > 1e-9)) {
    return kNaN;
  }
  // 几乎平行于 z 轴时，"绕 z 的朝向"没有意义：atan2 会给出对噪声极敏感的数
  const double horizontal = std::sqrt(x_axis.x * x_axis.x + x_axis.y * x_axis.y);
  if (horizontal / norm < 0.2) {
    return kNaN;
  }
  if (ill_defined != nullptr) {
    *ill_defined = false;
  }
  return std::atan2(x_axis.y, x_axis.x);
}

std::string pose_frame_id(const CameraExtrinsic & extrinsic)
{
  return extrinsic.usable() ? std::string(kRobotBaseFrame) : std::string(kCameraOpticalFrame);
}

CameraExtrinsic make_extrinsic_from_transform(
  const tf::Transform & base_from_camera, std::string origin)
{
  CameraExtrinsic extrinsic;
  extrinsic.measured = true;
  extrinsic.source = ExtrinsicSource::TF_RUNTIME;
  extrinsic.base_from_camera_m = base_from_camera.translation;
  extrinsic.origin = std::move(origin);

  // R_offset = R_base_from_camera * R_nominal^T（R_nominal 是正交阵，转置即逆）
  const Matrix3 nominal = nominal_optical_to_base_rotation();
  Matrix3 nominal_t{};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      nominal_t[row][column] = nominal[column][row];
    }
  }
  const Matrix3 offset = mat_mul(base_from_camera.rotation, nominal_t);

  // ZYX 分解：R = Rz(yaw)·Ry(pitch)·Rx(roll)
  const double cp = std::hypot(offset[0][0], offset[1][0]);
  extrinsic.yaw_rad = std::atan2(offset[1][0], offset[0][0]);
  extrinsic.roll_rad = std::atan2(offset[2][1], offset[2][2]);
  extrinsic.pitch_rad = std::atan2(-offset[2][0], cp);
  if (cp < 1e-9) {
    // 万向锁：roll/yaw 只有组合有意义，约定 roll 取 0，全部吸收进 yaw
    extrinsic.roll_rad = 0.0;
    extrinsic.yaw_rad = std::atan2(-offset[0][1], offset[1][1]);
  }
  if (!extrinsic.usable()) {
    extrinsic.unusable_reason = "TF_TRANSFORM_NOT_FINITE";
  }
  return extrinsic;
}

CameraExtrinsic make_extrinsic(const CameraExtrinsicConfig & config)
{
  CameraExtrinsic extrinsic;
  if (!config.declared) {
    extrinsic.unusable_reason = "MOUNT_NOT_DECLARED";
    return extrinsic;
  }
  extrinsic.measured = true;
  extrinsic.source = (config.source == "tf") ? ExtrinsicSource::TF_RUNTIME
                                            : ExtrinsicSource::MEASURED_STATIC;
  extrinsic.base_from_camera_m = Vec3{config.x_m, config.y_m, config.z_m};
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  extrinsic.roll_rad = config.roll_deg * kDegToRad;
  extrinsic.pitch_rad = config.pitch_deg * kDegToRad;
  extrinsic.yaw_rad = config.yaw_deg * kDegToRad;
  extrinsic.origin = config.origin;
  if (extrinsic.origin.empty()) {
    // 没有来源 = 无法追溯，等同不可用
    extrinsic.measured = false;
    extrinsic.source = ExtrinsicSource::NONE;
    extrinsic.unusable_reason = "MOUNT_ORIGIN_MISSING";
    return extrinsic;
  }
  if (!extrinsic.usable()) {
    extrinsic.unusable_reason = "MOUNT_NOT_FINITE";
  }
  return extrinsic;
}

}  // namespace nvwa::facts
