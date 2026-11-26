// 退化检测的回归测试。
//
// 守的边界：GICP 收敛 ≠ 位姿被约束。信息矩阵在某个方向上没有特征值时，
// 优化器照样报 converged，那个方向的解是"随便漂"。
#include <gtest/gtest.h>

#include <limits>

#include "nvwa_registration_health/degeneracy.hpp"

using nvwa::registration::analyzeDegeneracy;
using nvwa::registration::DegeneracyParams;
using nvwa::registration::Dof;
using nvwa::registration::describe;

namespace
{
// 切空间顺序：[rx, ry, rz, tx, ty, tz]
constexpr int kTz = 5;
constexpr int kTy = 4;
constexpr int kRz = 2;

Eigen::Matrix<double, 6, 6> diagonal(double rx, double ry, double rz,
                                     double tx, double ty, double tz)
{
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.diagonal() << rx, ry, rz, tx, ty, tz;
  return H;
}
}  // namespace

TEST(Degeneracy, WellConditionedIsNotDegenerate)
{
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 100), 500);
  EXPECT_TRUE(r.valid);
  EXPECT_FALSE(r.degenerate);
  EXPECT_STREQ(r.reason, "OK");
  EXPECT_NEAR(r.condition_number, 1.0, 1e-9);
}

TEST(Degeneracy, ZeroEigenvalueInTzIsDetected)
{
  // 平坦地面配准：竖直方向几乎没有约束
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 0.0), 500);
  EXPECT_TRUE(r.valid);
  EXPECT_TRUE(r.degenerate);
  EXPECT_TRUE(r.degenerate_mask & (1u << kTz)) << "应当检出 TZ 退化";
  EXPECT_EQ(r.weakest, Dof::TZ);
  // 最弱方向主要是平移分量，应给出方向
  EXPECT_NEAR(r.weak_translation_dir.norm(), 1.0, 1e-9);
  EXPECT_NEAR(std::abs(r.weak_translation_dir.z()), 1.0, 1e-6);
}

TEST(Degeneracy, ZeroEigenvalueInTyGivesYDirection)
{
  // 长走廊：沿走廊方向（y）无约束
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 0.0, 100), 500);
  EXPECT_TRUE(r.degenerate);
  EXPECT_TRUE(r.degenerate_mask & (1u << kTy));
  EXPECT_NEAR(std::abs(r.weak_translation_dir.y()), 1.0, 1e-6);
}

TEST(Degeneracy, WeakButNonZeroEigenvalueIsDetectedByRatio)
{
  // 特征值不为 0，但比最大值小 5 个数量级 -> 相对判据要能抓住
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 1e-3), 500);
  EXPECT_TRUE(r.degenerate);
  EXPECT_TRUE(r.degenerate_mask & (1u << kTz));
}

TEST(Degeneracy, ZeroRotationEigenvalueIsDetected)
{
  const auto r = analyzeDegeneracy(diagonal(100, 100, 0.0, 100, 100, 100), 500);
  EXPECT_TRUE(r.degenerate);
  EXPECT_TRUE(r.degenerate_mask & (1u << kRz));
  EXPECT_EQ(r.weakest, Dof::RZ);
}

TEST(Degeneracy, TooFewInliersIsInvalid)
{
  DegeneracyParams p;
  p.min_inliers = 30;
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 100), 5, p);
  EXPECT_FALSE(r.valid);
  EXPECT_TRUE(r.degenerate) << "内点太少不能当作可信";
  EXPECT_STREQ(r.reason, "TOO_FEW_INLIERS");
}

TEST(Degeneracy, NonFiniteInformationMatrixIsInvalid)
{
  auto H = diagonal(100, 100, 100, 100, 100, 100);
  H(0, 0) = std::numeric_limits<double>::quiet_NaN();
  const auto r = analyzeDegeneracy(H, 500);
  EXPECT_FALSE(r.valid);
  EXPECT_STREQ(r.reason, "H_NOT_FINITE");
}

TEST(Degeneracy, AllZeroHessianIsDegenerate)
{
  const auto r = analyzeDegeneracy(Eigen::Matrix<double, 6, 6>::Zero(), 500);
  EXPECT_TRUE(r.valid);
  EXPECT_TRUE(r.degenerate);
  EXPECT_EQ(r.degenerate_mask, 0x3Fu) << "全部自由度都没有约束";
}

TEST(Degeneracy, AsymmetricHIsHandled)
{
  // 上游累加可能带来微小非对称，不能因此崩掉或给出错误谱
  auto H = diagonal(100, 100, 100, 100, 0.0, 100);
  H(0, 1) = 1e-9;
  const auto r = analyzeDegeneracy(H, 500);
  EXPECT_TRUE(r.valid);
  EXPECT_TRUE(r.degenerate_mask & (1u << kTy));
}

TEST(Degeneracy, DescribeMentionsDegenerateAxes)
{
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 0.0, 0.0), 500);
  const std::string text = describe(r);
  EXPECT_NE(text.find("TY"), std::string::npos) << text;
  EXPECT_NE(text.find("TZ"), std::string::npos) << text;

  const auto good = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 100), 500);
  EXPECT_EQ(describe(good), "OK");
}

// ---- A53-F05：这些是过去被 |λ| 判据掩盖掉的非法输入 ----

TEST(Degeneracy, NegativeEigenvalueIsRejectedNotAbsoluteValued)
{
  // diag(-100, 100, 100, 100, 100, 100)：取绝对值后所有 |λ| 都是 100，
  // 条件数 1、满秩，看起来"完全健康"。但它根本不是合法的半正定信息矩阵。
  auto H = diagonal(100, 100, 100, 100, 100, 100);
  H(0, 0) = -100.0;
  const auto r = analyzeDegeneracy(H, 500);
  EXPECT_FALSE(r.valid) << "负特征值必须拒绝，不能取绝对值";
  EXPECT_TRUE(r.degenerate);
  EXPECT_STREQ(r.reason, "H_NOT_PSD");
  EXPECT_LT(r.min_eigenvalue, 0.0);
}

TEST(Degeneracy, MildNegativeNoiseIsTolerated)
{
  // 数值噪声级别的极小负特征值不该把整份证据判死。
  auto H = diagonal(100, 100, 100, 100, 100, 100);
  H(0, 0) = -1e-12;
  const auto r = analyzeDegeneracy(H, 500);
  EXPECT_TRUE(r.valid) << r.reason;
}

TEST(Degeneracy, ClearlyAsymmetricMatrixIsRejected)
{
  // 信息矩阵由 J^T J 而来，理论上严格对称。明显非对称说明上游有 bug，
  // 此时它的谱不代表任何约束，取对称部分再分解只是掩盖问题。
  auto H = diagonal(100, 100, 100, 100, 100, 100);
  H(0, 1) = 50.0;
  const auto r = analyzeDegeneracy(H, 500);
  EXPECT_FALSE(r.valid);
  EXPECT_STREQ(r.reason, "H_ASYMMETRIC");
}

TEST(Degeneracy, EffectiveRankIsReported)
{
  const auto full = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 100), 500);
  EXPECT_EQ(full.effective_rank, 6u);

  const auto partial = analyzeDegeneracy(diagonal(100, 100, 100, 100, 0.0, 100), 500);
  EXPECT_EQ(partial.effective_rank, 5u);
  EXPECT_TRUE(partial.degenerate);
}

TEST(Degeneracy, IllegalParamsAreRejected)
{
  DegeneracyParams bad;
  bad.min_abs_eigenvalue = -1.0;   // 负的绝对下限等于永不触发
  const auto r = analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 100), 500, bad);
  EXPECT_FALSE(r.valid);
  EXPECT_STREQ(r.reason, "BAD_DEGENERACY_PARAMS");

  DegeneracyParams bad_ratio;
  bad_ratio.min_ratio = 2.0;       // 比例不可能大于 1
  EXPECT_STREQ(
    analyzeDegeneracy(diagonal(100, 100, 100, 100, 100, 100), 500, bad_ratio).reason,
    "BAD_DEGENERACY_PARAMS");
}

TEST(Degeneracy, RotationAndTranslationBlocksAreReportedSeparately)
{
  // 条件数把 rad^2 和 m^2 混在一起算，量纲不可比。
  // 单独给出两块的对角元，调用方才能在同一量纲内比较。
  const auto H = diagonal(10, 20, 30, 4000, 5000, 6000);
  const auto r = analyzeDegeneracy(H, 500);
  ASSERT_TRUE(r.valid);
  EXPECT_NEAR(r.diagonal_rotation[0], 10.0, 1e-12);
  EXPECT_NEAR(r.diagonal_translation[2], 6000.0, 1e-12);
}
