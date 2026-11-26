// 协方差校验与轴序换算的回归测试（A53-F01 / A53-F06）。
//
// 这两件事都属于"错了也不会立刻炸"的类型：
//   * 放过一个负方差，下游会拿它算出 std=NaN 或者更糟的负数；
//   * 轴序只搬行不搬列，得到的矩阵仍然对称、仍然半正定、数值完全合理，
//     只是它描述的是另一个姿态 —— 没有任何运行期检查能发现。
// 所以只能用反例测试把边界钉住。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <Eigen/Eigenvalues>

#include "nvwa_registration_health/covariance.hpp"
#include "nvwa_registration_health/degeneracy.hpp"

using nvwa::registration::covarianceFromInformation;
using nvwa::registration::CovarianceParams;
using nvwa::registration::CovarianceReport;
using nvwa::registration::kVarPitch;
using nvwa::registration::kVarRoll;
using nvwa::registration::kVarX;
using nvwa::registration::kVarY;
using nvwa::registration::kVarYaw;
using nvwa::registration::kVarZ;
using nvwa::registration::rosAxisPermutation;
using nvwa::registration::RosCovariance;
using nvwa::registration::unknownCovariance;
using nvwa::registration::validateRosCovariance;

namespace
{
double nan()
{
  return std::numeric_limits<double>::quiet_NaN();
}

// 一个各项都在门限内的正常协方差：位置 1 cm 标准差、yaw 0.5°、横滚俯仰 0.2°
RosCovariance healthy()
{
  RosCovariance cov{};
  cov.fill(0.0);
  cov[kVarX] = 1e-4;
  cov[kVarY] = 1e-4;
  cov[kVarZ] = 4e-4;
  cov[kVarRoll] = 1e-5;
  cov[kVarPitch] = 1e-5;
  cov[kVarYaw] = 7.6e-5;
  return cov;
}

Eigen::Matrix<double, 6, 6> diagonalH(double rx, double ry, double rz,
                                      double tx, double ty, double tz)
{
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.diagonal() << rx, ry, rz, tx, ty, tz;
  return H;
}
}  // namespace

// ---- F01：完整协方差校验 ----

TEST(Covariance, HealthyCovariancePasses)
{
  const auto r = validateRosCovariance(healthy());
  EXPECT_TRUE(r.valid) << r.reason;
  EXPECT_TRUE(r.all_finite);
  EXPECT_TRUE(r.symmetric);
  EXPECT_TRUE(r.positive_semidefinite);
  EXPECT_TRUE(r.diagonal_non_negative);
  EXPECT_STREQ(r.reason, "OK");
}

TEST(Covariance, StdValuesMatchDiagonals)
{
  const auto r = validateRosCovariance(healthy());
  ASSERT_TRUE(r.valid);
  EXPECT_NEAR(r.position_std[0], 0.01, 1e-9);
  EXPECT_NEAR(r.position_std[2], 0.02, 1e-9);
  EXPECT_NEAR(r.yaw_std_rad, std::sqrt(7.6e-5), 1e-12);
}

TEST(Covariance, NegativeVarianceIsRejected)
{
  // 这是原来的漏洞：只比上限的话，-100 确实"没有超过上限"。
  auto cov = healthy();
  cov[kVarX] = -100.0;
  cov[kVarY] = -100.0;
  cov[kVarZ] = -100.0;
  const auto r = validateRosCovariance(cov);
  EXPECT_FALSE(r.valid);
  EXPECT_STREQ(r.reason, "COV_NEGATIVE_VARIANCE");
}

TEST(Covariance, SingleNegativeDiagonalIsRejected)
{
  auto cov = healthy();
  cov[kVarPitch] = -1e-12;   // 只负一点点也是非法
  EXPECT_STREQ(validateRosCovariance(cov).reason, "COV_NEGATIVE_VARIANCE");
}

TEST(Covariance, AnyNaNElementIsRejected)
{
  auto cov = healthy();
  cov[2 * 6 + 5] = nan();   // 非对角项
  const auto r = validateRosCovariance(cov);
  EXPECT_FALSE(r.valid);
  EXPECT_FALSE(r.all_finite) << "部分已知没有意义：缺一块就推不出任何方向";
  EXPECT_STREQ(r.reason, "COV_NOT_FINITE");
}

TEST(Covariance, AsymmetricCovarianceIsRejected)
{
  auto cov = healthy();
  cov[0 * 6 + 1] = 1e-2;
  cov[1 * 6 + 0] = -1e-2;
  EXPECT_STREQ(validateRosCovariance(cov).reason, "COV_ASYMMETRIC");
}

TEST(Covariance, NonPositiveSemidefiniteIsRejected)
{
  // 对角合法、对称，但强相关使其非半正定：这组数字看着很正常。
  auto cov = healthy();
  cov[0 * 6 + 1] = 1e-3;
  cov[1 * 6 + 0] = 1e-3;
  cov[kVarX] = 1e-4;
  cov[kVarY] = 1e-4;
  // 2x2 子块 [[1e-4, 1e-3], [1e-3, 1e-4]] 的特征值是 1.1e-3 与 -0.9e-3
  const auto r = validateRosCovariance(cov);
  EXPECT_FALSE(r.valid);
  EXPECT_TRUE(r.symmetric) << "对称不等于合法";
  EXPECT_STREQ(r.reason, "COV_NOT_PSD");
}

TEST(Covariance, CorrelatedDirectionIsRejectedEvenWhenAxesLookFine)
{
  // 三个方差都远小于单轴上限，但两个方向的强相关使某个**组合方向**极不确定。
  // 只查对角元的写法会放过它。
  auto cov = healthy();
  cov[kVarX] = 9.5e-3;
  cov[kVarY] = 9.5e-3;
  cov[kVarZ] = 9.5e-3;
  for (const auto pair : {std::pair<int, int>{0, 1}, {0, 2}, {1, 2}}) {
    cov[static_cast<std::size_t>(pair.first * 6 + pair.second)] = 9.4e-3;
    cov[static_cast<std::size_t>(pair.second * 6 + pair.first)] = 9.4e-3;
  }
  // 每个单轴方差 9.5e-3 都在 1e-2 门限内，但三轴同向强相关时，
  // 组合方向的特征值约 2.83e-2 —— 超过了组合门限。
  const auto r = validateRosCovariance(cov);
  EXPECT_FALSE(r.valid);
  EXPECT_STREQ(r.reason, "COV_POSITION_DEGENERATE");
  EXPECT_GT(r.max_translation_eigenvalue, 0.02);
}

TEST(Covariance, LargeSingleAxisVarianceIsRejected)
{
  auto cov = healthy();
  cov[kVarZ] = 1.0;
  EXPECT_STREQ(validateRosCovariance(cov).reason, "COV_POSITION_VARIANCE_HIGH");
}

TEST(Covariance, LargeYawVarianceIsRejected)
{
  auto cov = healthy();
  cov[kVarYaw] = 1.0;
  EXPECT_STREQ(validateRosCovariance(cov).reason, "COV_YAW_VARIANCE_HIGH");
}

TEST(Covariance, LargeTiltVarianceIsRejected)
{
  auto cov = healthy();
  cov[kVarRoll] = 1.0;
  EXPECT_STREQ(validateRosCovariance(cov).reason, "COV_TILT_VARIANCE_HIGH");
}

TEST(Covariance, AllUnknownIsRejectedNotAcceptedAsZero)
{
  // 全 NaN 的协方差必须判 UNKNOWN，绝不能因为"没有非法数值"就放行。
  const auto r = validateRosCovariance(unknownCovariance());
  EXPECT_FALSE(r.valid);
  EXPECT_STREQ(r.reason, "COV_NOT_FINITE");
}

// ---- F06：轴序换算 ----

TEST(Covariance, PermutationIsGicpToRos)
{
  const auto & perm = rosAxisPermutation();
  // ROS[0]=x 取自 GICP 的 tx(3)，ROS[3]=roll 取自 GICP 的 rx(0)
  EXPECT_EQ(perm[0], 3);
  EXPECT_EQ(perm[1], 4);
  EXPECT_EQ(perm[2], 5);
  EXPECT_EQ(perm[3], 0);
  EXPECT_EQ(perm[4], 1);
  EXPECT_EQ(perm[5], 2);
}

TEST(Covariance, DiagonalInformationMapsToCorrectRosAxes)
{
  // 每个轴的刚度都不同，一旦轴序搬错，数值会落到别的轴上，立刻能看出来。
  const auto H = diagonalH(400, 500, 600, 700, 800, 900);
  const auto result = covarianceFromInformation(H, 1.0);
  ASSERT_TRUE(result.ok) << result.reason;

  EXPECT_NEAR(result.covariance[kVarX], 1.0 / 700.0, 1e-12);
  EXPECT_NEAR(result.covariance[kVarY], 1.0 / 800.0, 1e-12);
  EXPECT_NEAR(result.covariance[kVarZ], 1.0 / 900.0, 1e-12);
  EXPECT_NEAR(result.covariance[kVarRoll], 1.0 / 400.0, 1e-12);
  EXPECT_NEAR(result.covariance[kVarPitch], 1.0 / 500.0, 1e-12);
  EXPECT_NEAR(result.covariance[kVarYaw], 1.0 / 600.0, 1e-12);
}

TEST(Covariance, CrossTermsArePermutedInBothRowsAndColumns)
{
  // 只搬行不搬列会得到非对称矩阵（进而被判 COV_ASYMMETRIC），
  // 这里再做一次显式 P Σ Pᵀ 对照，确保交叉项真的落在正确位置。
  Eigen::Matrix<double, 6, 6> H = diagonalH(400, 500, 600, 700, 800, 900);
  H(2, 3) = H(3, 2) = 40.0;   // rz 与 tx 的耦合

  const auto result = covarianceFromInformation(H, 1.0);
  ASSERT_TRUE(result.ok) << result.reason;

  // 手算参考：Σ_gicp = σ²H⁻¹，再按 P 重排
  const Eigen::Matrix<double, 6, 6> reference = H.inverse();
  Eigen::Matrix<double, 6, 6> P = Eigen::Matrix<double, 6, 6>::Zero();
  const auto & perm = rosAxisPermutation();
  for (int i = 0; i < 6; ++i) {
    P(i, perm[static_cast<std::size_t>(i)]) = 1.0;
  }
  const Eigen::Matrix<double, 6, 6> expected = P * (reference * P.transpose());

  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      EXPECT_NEAR(result.covariance[static_cast<std::size_t>(r * 6 + c)],
        expected(r, c), 1e-12) << "行列 " << r << "," << c;
    }
  }
  // 交叉项确实存在：yaw 与 x 之间
  EXPECT_GT(std::abs(result.covariance[5 * 6 + 0]), 1e-15);
  EXPECT_NEAR(result.covariance[5 * 6 + 0], result.covariance[0 * 6 + 5], 1e-15);
}

TEST(Covariance, MissingResidualScaleIsUnknown)
{
  // H⁻¹ 没有米制单位。不给噪声尺度就是不知道，不是"默认 1"。
  const auto H = diagonalH(400, 500, 600, 700, 800, 900);
  for (double scale : {nan(), 0.0, -1.0}) {
    const auto result = covarianceFromInformation(H, scale);
    EXPECT_FALSE(result.ok);
    EXPECT_STREQ(result.reason, "RESIDUAL_SCALE_UNKNOWN");
  }
}

TEST(Covariance, DegenerateInformationYieldsUnknownNotDampedNumbers)
{
  // tz 方向没有约束：H⁻¹ 在该方向趋于无穷。
  // 用伪逆/加阻尼硬凑会得到一个"看起来像协方差"的数，但它是编的。
  const auto H = diagonalH(400, 500, 600, 700, 800, 0.0);
  const auto result = covarianceFromInformation(H, 1.0);
  EXPECT_FALSE(result.ok);
  EXPECT_STREQ(result.reason, "H_DEGENERATE");
  const auto unknown = unknownCovariance();
  for (std::size_t i = 0; i < result.covariance.size(); ++i) {
    EXPECT_TRUE(std::isnan(result.covariance[i])) << "拒绝时必须整体 UNKNOWN，不能填零";
    EXPECT_TRUE(std::isnan(unknown[i]));
  }
}

TEST(Covariance, NonFiniteInformationIsRejected)
{
  Eigen::Matrix<double, 6, 6> H = diagonalH(400, 500, 600, 700, 800, 900);
  H(0, 0) = nan();
  const auto result = covarianceFromInformation(H, 1.0);
  EXPECT_FALSE(result.ok);
  EXPECT_STREQ(result.reason, "H_NOT_FINITE");
}

TEST(Covariance, NonPsdInformationIsRejected)
{
  // 明显负特征值：不是合法信息矩阵，任何由它推出的"协方差"都无意义。
  const auto H = diagonalH(-100, 100, 100, 100, 100, 100);
  const auto result = covarianceFromInformation(H, 1.0);
  EXPECT_FALSE(result.ok);
  EXPECT_STREQ(result.reason, "H_NOT_PSD");
}

TEST(Covariance, ResultIsRevalidatedAfterConversion)
{
  // 换算结果同样要过完整校验：σ 太大时会推出超出容差的方差，
  // 此时应判 UNKNOWN 而不是"因为是算出来的所以免检"。
  const auto H = diagonalH(400, 500, 600, 700, 800, 900);
  const auto result = covarianceFromInformation(H, 3.0);   // σ=3 m，明显过大
  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string(result.reason), std::string("OK"));
}
