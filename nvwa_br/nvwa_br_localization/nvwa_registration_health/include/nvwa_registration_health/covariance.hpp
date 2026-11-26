// 位姿协方差的数学层：校验与轴序换算（A53-F01 / A53-F06）。
//
// 本文件是配准数学的**唯一**实现处。Watchdog 只决定"这份证据能不能用"，
// 不自己再写一遍矩阵判据。
//
// 轴序陷阱
// --------
//   small_gicp `RegistrationResult::H` 的切空间顺序是 [rx, ry, rz, tx, ty, tz]
//   ROS `PoseWithCovariance` 的顺序是            [x,  y,  z,  roll, pitch, yaw]
//
// 两者顺序相反。换算时**行列都要重排**，写成 Σ_ROS = P Σ_GICP Pᵀ；
// 只搬行不搬列会把交叉协方差项错位，得到的矩阵仍然对称、仍然半正定、
// 数值看着完全合理——只是它描述的是另一个姿态。没有任何运行期检查能发现
// 这种错误，所以只能靠这里唯一的实现 + 反例测试守住。
//
// H⁻¹ 是什么、不是什么
// --------------------
//   Σ ≈ σ²·H⁻¹ 只在**局部线性化 + 残差独立同分布 + 该噪声尺度 σ 已知**
//   的前提下才是位姿协方差的近似。H⁻¹ 本身**没有米制单位**，
//   直接当米制的定位精度是错的。
//
//   所以：`covarianceFromInformation()` 必须显式传入残差尺度 σ；
//   不给 σ 就返回 UNKNOWN（全 NaN），绝不猜、绝不填零、绝不加阻尼凑一个数。
#ifndef NVWA_REGISTRATION_HEALTH__COVARIANCE_HPP_
#define NVWA_REGISTRATION_HEALTH__COVARIANCE_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <string>

#include <Eigen/Geometry>

#include "nvwa_registration_health/degeneracy.hpp"

namespace nvwa
{
namespace registration
{

/// ROS 约定顺序的 6×6 位姿协方差，行优先：
/// 下标 = 行*6 + 列，顺序 (x, y, z, roll, pitch, yaw)，单位 m² / rad²。
using RosCovariance = std::array<double, 36>;

inline double unknownValue()
{
  return std::numeric_limits<double>::quiet_NaN();
}

inline RosCovariance unknownCovariance()
{
  RosCovariance cov;
  cov.fill(unknownValue());
  return cov;
}

// ROS 顺序下的对角下标
constexpr std::size_t kVarX = 0 * 6 + 0;
constexpr std::size_t kVarY = 1 * 6 + 1;
constexpr std::size_t kVarZ = 2 * 6 + 2;
constexpr std::size_t kVarRoll = 3 * 6 + 3;
constexpr std::size_t kVarPitch = 4 * 6 + 4;
constexpr std::size_t kVarYaw = 5 * 6 + 5;

struct CovarianceParams
{
  /// 非对称容差，相对于 max|Σ_ij|。
  double max_asymmetry_ratio = 1e-6;
  /// 负特征值容差，相对于 max|λ|。
  double max_negative_ratio = 1e-9;
  /// 平移方向方差上限（m²）。超过说明该方向基本没有约束。
  double max_position_var_m2 = 0.01;
  /// 偏航方差上限（rad²）。
  double max_yaw_var_rad2 = 0.003;
  /// 横滚/俯仰方差上限（rad²）。地面机器人对倾斜敏感，默认按 5° 标准差取。
  double max_roll_var_rad2 = 0.0076;
  double max_pitch_var_rad2 = 0.0076;
  /// 平移 3×3 子块最大特征值上限（m²）：任意方向的组合退化也要挡。
  double max_translation_eigenvalue_m2 = 0.02;
  /// 旋转 3×3 子块最大特征值上限（rad²）。
  double max_rotation_eigenvalue_rad2 = 0.02;
};

/// 协方差可用性判定。
struct CovarianceReport
{
  bool valid = false;                  ///< 能否用于任何可信用途
  bool all_finite = false;             ///< 36 个元素全部有限
  bool symmetric = false;              ///< 在容差内对称
  bool positive_semidefinite = false;  ///< 在容差内半正定
  bool diagonal_non_negative = false;  ///< 6 个方差都 ≥ 0
  double max_asymmetry_ratio = 0.0;
  double min_eigenvalue = 0.0;
  double max_translation_eigenvalue = 0.0;
  double max_rotation_eigenvalue = 0.0;
  /// 平移三轴标准差（m）。未知时全 NaN。
  std::array<double, 3> position_std{{unknownValue(), unknownValue(), unknownValue()}};
  double yaw_std_rad = unknownValue();
  double roll_std_rad = unknownValue();
  double pitch_std_rad = unknownValue();
  const char * reason = "UNKNOWN";
};

/// 把 ROS 顺序的 36 元素协方差转成 6×6 矩阵。不校验，纯搬运。
Eigen::Matrix<double, 6, 6> toMatrix(const RosCovariance & cov);

/// 把 6×6 矩阵写回 ROS 顺序的 36 元素。
RosCovariance fromMatrix(const Eigen::Matrix<double, 6, 6> & matrix);

/// 完整校验 ROS 顺序协方差。
///
/// 检查项按"越基础越先"的顺序：有限值 → 对角非负 → 对称 → 半正定 →
/// 分块与单轴上限。任何一项不过都判 UNKNOWN，并把原因写进 reason。
CovarianceReport validateRosCovariance(
  const RosCovariance & cov,
  const CovarianceParams & params = {});

/// H → ROS 协方差换算结果。
struct InformationCovarianceResult
{
  RosCovariance covariance = unknownCovariance();
  bool ok = false;
  const char * reason = "UNKNOWN";
  /// 换算后重新做一次完整校验（换算结果同样要过门槛，不能因为"是算出来的"就免检）
  CovarianceReport validation{};
};

/// 由信息矩阵 H 换算 ROS 顺序位姿协方差。
///
/// `residual_scale` 是每个点的残差标准差 σ（米）。**必须显式给出**：
/// H⁻¹ 本身无米制单位，不除以已知噪声尺度就不能当米制不确定度。
/// 传 NaN 或 ≤ 0 直接判 UNKNOWN —— 不给就是不知道，不是"默认 1"。
///
/// `degeneracy` 用于提前拒绝奇异/退化的 H：明显退化时 H⁻¹ 没有意义，
/// 这里不会用加阻尼、伪逆之类的手段硬凑一个数。
InformationCovarianceResult covarianceFromInformation(
  const Eigen::Matrix<double, 6, 6> & H,
  double residual_scale,
  const DegeneracyParams & degeneracy_params = {},
  const CovarianceParams & covariance_params = {});

/// GICP 切空间顺序 → ROS 顺序的重排表。ROS 第 i 项取自 GICP 第 perm[i] 项。
const std::array<int, 6> & rosAxisPermutation();

/// 供日志使用的一句话描述。
std::string describeCovariance(const CovarianceReport & report);

}  // namespace registration
}  // namespace nvwa

#endif  // NVWA_REGISTRATION_HEALTH__COVARIANCE_HPP_
