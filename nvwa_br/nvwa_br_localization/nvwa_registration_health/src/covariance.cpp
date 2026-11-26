#include "nvwa_registration_health/covariance.hpp"

#include <cmath>
#include <string>

#include <Eigen/Eigenvalues>

namespace nvwa
{
namespace registration
{

namespace
{
const std::array<int, 6> kPermutation{{3, 4, 5, 0, 1, 2}};

// GICP 顺序 [rx,ry,rz,tx,ty,tz] -> ROS 顺序 [x,y,z,roll,pitch,yaw]
// ROS[0]=x=GICP[3], ROS[3]=roll=GICP[0], 其余同理。
constexpr std::size_t kTranslationBegin = 0;
constexpr std::size_t kRotationBegin = 3;

double maxAbsEntry(const Eigen::Matrix<double, 6, 6> & m)
{
  return m.cwiseAbs().maxCoeff();
}
}  // namespace

const std::array<int, 6> & rosAxisPermutation()
{
  return kPermutation;
}

Eigen::Matrix<double, 6, 6> toMatrix(const RosCovariance & cov)
{
  Eigen::Matrix<double, 6, 6> m;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      m(r, c) = cov[static_cast<std::size_t>(r * 6 + c)];
    }
  }
  return m;
}

RosCovariance fromMatrix(const Eigen::Matrix<double, 6, 6> & matrix)
{
  RosCovariance cov{};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      cov[static_cast<std::size_t>(r * 6 + c)] = matrix(r, c);
    }
  }
  return cov;
}

CovarianceReport validateRosCovariance(
  const RosCovariance & cov, const CovarianceParams & params)
{
  CovarianceReport report;

  // 1) 有限值：任何一个元素是 NaN/Inf，整份协方差都不能用。
  //    "部分已知"没有意义——协方差是一个整体，缺一块就推不出任何方向的不确定度。
  for (double value : cov) {
    if (!std::isfinite(value)) {
      report.all_finite = false;
      report.reason = "COV_NOT_FINITE";
      return report;
    }
  }
  report.all_finite = true;

  // 2) 方差非负。负方差是非法输入，不是"很小"。
  //    注意：只比上限的写法会放过 -100，因为它确实"没超过上限"。
  const std::array<std::size_t, 6> diagonal{
    kVarX, kVarY, kVarZ, kVarRoll, kVarPitch, kVarYaw};
  for (std::size_t index : diagonal) {
    if (cov[index] < 0.0) {
      report.reason = "COV_NEGATIVE_VARIANCE";
      return report;
    }
  }
  report.diagonal_non_negative = true;

  const Eigen::Matrix<double, 6, 6> m = toMatrix(cov);
  const double scale = maxAbsEntry(m);

  // 3) 对称性。协方差必须对称；明显不对称说明数据本身错了。
  const double asym = (m - m.transpose()).cwiseAbs().maxCoeff();
  report.max_asymmetry_ratio = (scale > 0.0) ? asym / scale : 0.0;
  if (scale > 0.0 && asym > params.max_asymmetry_ratio * scale) {
    report.reason = "COV_ASYMMETRIC";
    return report;
  }
  report.symmetric = true;

  const Eigen::Matrix<double, 6, 6> sym = 0.5 * (m + m.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(sym);
  if (solver.info() != Eigen::Success) {
    report.reason = "COV_EIGEN_FAILED";
    return report;
  }
  const auto & evals = solver.eigenvalues();
  const double min_ev = evals(0);
  report.min_eigenvalue = min_ev;
  const double neg_tolerance = params.max_negative_ratio * std::max(scale, 1.0);
  if (min_ev < -neg_tolerance) {
    report.reason = "COV_NOT_PSD";
    return report;
  }
  report.positive_semidefinite = true;

  // 4) 单轴上限。先查单轴再查组合，是为了让诊断说出具体是哪一轴超标，
  //    而不是笼统地报一句"组合退化"。
  if (cov[kVarX] > params.max_position_var_m2 ||
    cov[kVarY] > params.max_position_var_m2 ||
    cov[kVarZ] > params.max_position_var_m2)
  {
    report.reason = "COV_POSITION_VARIANCE_HIGH";
    return report;
  }
  if (cov[kVarRoll] > params.max_roll_var_rad2 ||
    cov[kVarPitch] > params.max_pitch_var_rad2)
  {
    report.reason = "COV_TILT_VARIANCE_HIGH";
    return report;
  }
  if (cov[kVarYaw] > params.max_yaw_var_rad2) {
    report.reason = "COV_YAW_VARIANCE_HIGH";
    return report;
  }

  // 5) 组合方向退化。只看三个方差不够：两个方向强相关时，
  //    它们的组合方向仍可能极不确定，而每个单轴方差都在门限内。
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> trans_solver(
    sym.block<3, 3>(kTranslationBegin, kTranslationBegin));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rot_solver(
    sym.block<3, 3>(kRotationBegin, kRotationBegin));
  if (trans_solver.info() != Eigen::Success || rot_solver.info() != Eigen::Success) {
    report.reason = "COV_EIGEN_FAILED";
    return report;
  }
  report.max_translation_eigenvalue = trans_solver.eigenvalues()(2);
  report.max_rotation_eigenvalue = rot_solver.eigenvalues()(2);
  if (report.max_translation_eigenvalue > params.max_translation_eigenvalue_m2) {
    report.reason = "COV_POSITION_DEGENERATE";
    return report;
  }
  if (report.max_rotation_eigenvalue > params.max_rotation_eigenvalue_rad2) {
    report.reason = "COV_ROTATION_DEGENERATE";
    return report;
  }

  report.valid = true;
  report.reason = "OK";
  report.position_std = {{std::sqrt(cov[kVarX]), std::sqrt(cov[kVarY]),
    std::sqrt(cov[kVarZ])}};
  report.roll_std_rad = std::sqrt(cov[kVarRoll]);
  report.pitch_std_rad = std::sqrt(cov[kVarPitch]);
  report.yaw_std_rad = std::sqrt(cov[kVarYaw]);
  return report;
}

InformationCovarianceResult covarianceFromInformation(
  const Eigen::Matrix<double, 6, 6> & H,
  double residual_scale,
  const DegeneracyParams & degeneracy_params,
  const CovarianceParams & covariance_params)
{
  InformationCovarianceResult result;

  // 残差尺度必须显式给出。H⁻¹ 无米制单位，不除以已知噪声尺度就不是米制不确定度。
  // 不给就 UNKNOWN —— 不猜、不默认 1、不加阻尼。
  if (!std::isfinite(residual_scale) || residual_scale <= 0.0) {
    result.reason = "RESIDUAL_SCALE_UNKNOWN";
    return result;
  }

  // 内点数由调用方另行保证，这里只做矩阵本身的分析，所以不设内点门槛。
  DegeneracyParams matrix_only = degeneracy_params;
  matrix_only.min_inliers = 0;
  const DegeneracyReport degeneracy = analyzeDegeneracy(H, 0, matrix_only);
  if (!degeneracy.valid) {
    result.reason = degeneracy.reason;
    return result;
  }
  if (degeneracy.degenerate) {
    // 有方向约束不足时 H⁻¹ 在该方向趋于无穷。用伪逆/加阻尼硬凑出来的
    // 数字会"看起来"是一个协方差，但它描述的不是这台车这个位姿。
    result.reason = "H_DEGENERATE";
    return result;
  }

  const Eigen::Matrix<double, 6, 6> sym = 0.5 * (H + H.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(sym);
  if (solver.info() != Eigen::Success) {
    result.reason = "COV_EIGEN_FAILED";
    return result;
  }
  const auto & evals = solver.eigenvalues();
  if (evals(0) <= 0.0) {
    result.reason = "H_SINGULAR";
    return result;
  }

  const double sigma2 = residual_scale * residual_scale;
  Eigen::Matrix<double, 6, 1> inv_evals;
  for (int i = 0; i < 6; ++i) {
    inv_evals(i) = sigma2 / evals(i);
  }
  const Eigen::Matrix<double, 6, 6> gicp_cov =
    solver.eigenvectors() * inv_evals.asDiagonal() * solver.eigenvectors().transpose();

  // 轴序重排：Σ_ROS = P Σ_GICP Pᵀ，行列都换。
  Eigen::Matrix<double, 6, 6> ros_cov;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      ros_cov(r, c) = gicp_cov(kPermutation[static_cast<std::size_t>(r)],
        kPermutation[static_cast<std::size_t>(c)]);
    }
  }

  result.covariance = fromMatrix(ros_cov);
  // 换算出来的东西同样要过完整校验，不能因为"是算出来的"就免检。
  result.validation = validateRosCovariance(result.covariance, covariance_params);
  result.ok = result.validation.valid;
  result.reason = result.validation.valid ? "OK" : result.validation.reason;
  if (!result.ok) {
    result.covariance = unknownCovariance();
  }
  return result;
}

std::string describeCovariance(const CovarianceReport & report)
{
  if (report.valid) {
    return "OK";
  }
  return std::string("INVALID(") + report.reason + ")";
}

}  // namespace registration
}  // namespace nvwa
