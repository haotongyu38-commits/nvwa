// 开机归零的回归测试（A02）。
//
// 这些用例守的边界：未冻结时必须是 UNKNOWN；只有确认静止才允许冻结；
// 数据断流/时间倒流/位姿非法时必须清零重来，不能把错误位姿烧成原点。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "point_lio_adapter/odometry_zero.hpp"

using nvwa::localization::OdometryZero;

namespace
{
Eigen::Isometry3d makePose(double x, double y, double z, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, y, z);
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

Eigen::Matrix<double, 6, 1> twist(double vx, double wz)
{
  Eigen::Matrix<double, 6, 1> t = Eigen::Matrix<double, 6, 1>::Zero();
  t[0] = vx;
  t[5] = wz;
  return t;
}
}  // namespace

TEST(OdometryZero, UnknownUntilFrozen)
{
  OdometryZero zero;
  Eigen::Isometry3d out = makePose(9, 9, 9, 9);  // 故意放个脏值
  EXPECT_FALSE(zero.frozen());
  EXPECT_FALSE(zero.apply(makePose(1, 0, 0, 0), 0.0, &out));
  // 失败时不许改写出参：调用方要能保持 UNKNOWN
  EXPECT_DOUBLE_EQ(out.translation().x(), 9.0);
}

TEST(OdometryZero, FreezesOnlyAfterEnoughStaticSamples)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 5;
  OdometryZero zero(opt);

  const auto T = makePose(3.0, 4.0, 0.0, 0.5);
  for (int i = 0; i < 4; ++i) {
    zero.observe(T, twist(0.0, 0.0), 0.01 * i);
  }
  EXPECT_FALSE(zero.frozen()) << "样本不足时不许冻结";

  zero.observe(T, twist(0.0, 0.0), 0.04);
  EXPECT_TRUE(zero.frozen());
  EXPECT_EQ(zero.status().static_samples, 5u);
  EXPECT_TRUE(zero.status().has_freeze_pose);
}

TEST(OdometryZero, MovingRobotNeverFreezes)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 5;
  OdometryZero zero(opt);

  for (int i = 0; i < 50; ++i) {
    zero.observe(makePose(0.1 * i, 0, 0, 0), twist(0.5, 0.0), 0.01 * i);
  }
  EXPECT_FALSE(zero.frozen()) << "车在动就不许归零";
  EXPECT_EQ(zero.status().static_samples, 0u);
  // 一直在动 -> 从来没进过静止态，所以 motion_resets 保持 0；
  // 这是"静止->运动"的转移计数，不是"运动样本数"。
  EXPECT_EQ(zero.status().motion_resets, 0u);
}

TEST(OdometryZero, FreezePoseBecomesOrigin)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 1;
  OdometryZero zero(opt);

  const auto T0 = makePose(10.0, -3.0, 0.2, 1.2);
  zero.observe(T0, twist(0.0, 0.0), 0.0);
  ASSERT_TRUE(zero.frozen());

  Eigen::Isometry3d out;
  ASSERT_TRUE(zero.apply(T0, 0.0, &out));
  EXPECT_NEAR((out.matrix() - Eigen::Isometry3d::Identity().matrix()).norm(), 0.0, 1e-12);
}

TEST(OdometryZero, RelativeMotionIsPreserved)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 1;
  OdometryZero zero(opt);

  const auto T0 = makePose(2.0, 1.0, 0.0, 0.3);
  zero.observe(T0, twist(0.0, 0.0), 0.0);

  // 之后走了 (1, 0) 并转了 0.1 rad
  const auto T1 = makePose(3.0, 1.0, 0.0, 0.4);
  Eigen::Isometry3d out;
  ASSERT_TRUE(zero.apply(T1, 0.1, &out));

  // zero 系下的位移 = R0^T * (t1 - t0)
  const Eigen::Vector3d expected = T0.linear().transpose() * (T1.translation() - T0.translation());
  EXPECT_NEAR((out.translation() - expected).norm(), 0.0, 1e-12);
  EXPECT_NEAR(Eigen::AngleAxisd(out.linear()).angle(), 0.1, 1e-9);
}

TEST(OdometryZero, DataGapResetsStaticCounter)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 5;
  opt.max_sample_gap_s = 0.2;
  OdometryZero zero(opt);

  const auto T = makePose(0, 0, 0, 0);
  for (int i = 0; i < 4; ++i) {
    zero.observe(T, twist(0.0, 0.0), 0.01 * i);
  }
  EXPECT_EQ(zero.status().static_samples, 4u);

  // 断流 1 s 后继续静止：之前的连续静止不算数
  zero.observe(T, twist(0.0, 0.0), 1.01);
  EXPECT_EQ(zero.status().static_samples, 1u);
  EXPECT_FALSE(zero.frozen());
  EXPECT_GT(zero.status().gap_resets, 0u);
}

TEST(OdometryZero, TimeGoingBackwardsResets)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 3;
  OdometryZero zero(opt);

  const auto T = makePose(0, 0, 0, 0);
  zero.observe(T, twist(0.0, 0.0), 5.0);
  zero.observe(T, twist(0.0, 0.0), 5.01);
  zero.observe(T, twist(0.0, 0.0), 1.0);  // 时间倒流
  EXPECT_EQ(zero.status().static_samples, 0u);
  EXPECT_GT(zero.status().gap_resets, 0u);
}

TEST(OdometryZero, StalePoseIsRejected)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 1;
  opt.max_pose_age_s = 0.2;
  OdometryZero zero(opt);

  const auto T = makePose(0, 0, 0, 0);
  zero.observe(T, twist(0.0, 0.0), 0.0);
  ASSERT_TRUE(zero.frozen());

  Eigen::Isometry3d out;
  EXPECT_FALSE(zero.apply(T, 1.0, &out)) << "过期位姿不许当当前位置";
}

TEST(OdometryZero, NonFinitePoseIsRejected)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 1;
  OdometryZero zero(opt);

  Eigen::Isometry3d bad = Eigen::Isometry3d::Identity();
  bad.translation().x() = std::numeric_limits<double>::quiet_NaN();
  zero.observe(bad, twist(0.0, 0.0), 0.0);
  EXPECT_FALSE(zero.frozen());
  EXPECT_EQ(zero.status().static_samples, 0u);

  Eigen::Isometry3d out;
  EXPECT_FALSE(zero.apply(bad, 0.0, &out));
}

TEST(OdometryZero, ResetClearsState)
{
  OdometryZero::Options opt;
  opt.min_static_samples = 1;
  OdometryZero zero(opt);
  zero.observe(makePose(0, 0, 0, 0), twist(0.0, 0.0), 0.0);
  ASSERT_TRUE(zero.frozen());

  zero.reset();
  EXPECT_FALSE(zero.frozen());
  EXPECT_EQ(zero.status().static_samples, 0u);

  Eigen::Isometry3d out;
  EXPECT_FALSE(zero.apply(makePose(0, 0, 0, 0), 0.0, &out));
}

TEST(OdometryZero, NonFiniteTwistCountsAsMotion)
{
  // 速度是 NaN 时不能当成"静止"——宁可不归零
  OdometryZero::Options opt;
  opt.min_static_samples = 2;
  OdometryZero zero(opt);

  auto t = twist(0.0, 0.0);
  t[0] = std::numeric_limits<double>::quiet_NaN();
  const auto T = makePose(0, 0, 0, 0);
  zero.observe(T, t, 0.0);
  zero.observe(T, t, 0.01);
  EXPECT_FALSE(zero.frozen());
}
