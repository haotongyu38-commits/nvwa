// 定位健康状态机 + 漂移检测的回归测试（A07）。
//
// 守的边界：错误配准必须被拒且**不得污染基准**；状态切换必须有滞回；
// 故障必须靠新观测恢复，不能靠"超时"偷偷恢复。
#include <gtest/gtest.h>

#include <cmath>

#include "point_lio_adapter/localization_health.hpp"

using nvwa::localization::HealthPolicy;
using nvwa::localization::HealthState;
using nvwa::localization::LocalizationHealthMonitor;
using nvwa::localization::toString;

namespace
{
Eigen::Isometry3d at(double x, double y, double yaw = 0.0)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, y, 0.0);
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

HealthPolicy policy()
{
  HealthPolicy p;
  p.max_position_jump_m = 0.6;
  p.max_yaw_jump_deg = 30.0;
  p.good_frames_to_track = 3;
  p.bad_frames_to_degrade = 2;
  p.bad_frames_to_lost = 5;
  return p;
}
}  // namespace

TEST(Health, StartsUninitialized)
{
  LocalizationHealthMonitor m(policy());
  EXPECT_EQ(m.state(), HealthState::UNINITIALIZED);
  EXPECT_STREQ(m.diagnostic().reason, "NO_DATA");
}

TEST(Health, OdomValidWithoutGlobalIsOdomOnly)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  EXPECT_EQ(m.state(), HealthState::ODOM_ONLY);
  EXPECT_STREQ(m.diagnostic().reason, "NO_GLOBAL_POSE");
}

TEST(Health, OdomInvalidIsLost)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(false, 1.0);
  EXPECT_EQ(m.state(), HealthState::LOST);
  EXPECT_STREQ(m.diagnostic().reason, "ODOM_INVALID");
}

TEST(Health, NeedsConsecutiveGoodFramesToTrack)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);

  EXPECT_TRUE(m.observeGlobalPose(at(0, 0), true, 1.0));
  EXPECT_EQ(m.state(), HealthState::DEGRADED);  // 1 帧不够

  EXPECT_TRUE(m.observeGlobalPose(at(0, 0), true, 1.1));
  EXPECT_EQ(m.state(), HealthState::DEGRADED);  // 2 帧不够

  EXPECT_TRUE(m.observeGlobalPose(at(0, 0), true, 1.2));
  EXPECT_EQ(m.state(), HealthState::GLOBAL_TRACKING);  // 3 帧
}

TEST(Health, PositionJumpIsRejected)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.0 + 0.1 * i);
  }
  ASSERT_EQ(m.state(), HealthState::GLOBAL_TRACKING);

  // 一帧跳到 5 m 外：必须拒绝
  EXPECT_FALSE(m.observeGlobalPose(at(5.0, 0), true, 1.4));
  EXPECT_EQ(m.diagnostic().rejected_jumps, 1u);
  EXPECT_NEAR(m.diagnostic().last_jump_m, 5.0, 1e-9);
}

TEST(Health, RejectedJumpDoesNotPolluteBaseline)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.0 + 0.1 * i);
  }

  // 先来一帧离谱的
  EXPECT_FALSE(m.observeGlobalPose(at(5.0, 0), true, 1.4));
  // 再回到正确位置：若基准被污染，这帧也会被当成 5 m 跳变而拒绝
  EXPECT_TRUE(m.observeGlobalPose(at(0.05, 0), true, 1.5))
    << "被拒的帧绝不能更新可信基准";
}

TEST(Health, YawJumpIsRejected)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.0 + 0.1 * i);
  }

  const double yaw = 90.0 * M_PI / 180.0;
  EXPECT_FALSE(m.observeGlobalPose(at(0, 0, yaw), true, 1.4));
  EXPECT_GT(m.diagnostic().last_yaw_jump_deg, 30.0);
}

TEST(Health, DegradesThenLosesAfterConsecutiveBadFrames)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.0 + 0.1 * i);
  }
  ASSERT_EQ(m.state(), HealthState::GLOBAL_TRACKING);

  m.observeGlobalPose(at(0, 0), false, 1.4);  // 1 帧未收敛
  m.observeGlobalPose(at(0, 0), false, 1.5);  // 2 帧 -> DEGRADED
  EXPECT_EQ(m.state(), HealthState::DEGRADED);

  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), false, 1.6 + 0.1 * i);
  }
  EXPECT_EQ(m.state(), HealthState::LOST);
}

TEST(Health, NonFinitePoseCountsAsBad)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  Eigen::Isometry3d bad = Eigen::Isometry3d::Identity();
  bad.translation().x() = std::nan("");
  EXPECT_FALSE(m.observeGlobalPose(bad, true, 1.0));
  EXPECT_EQ(m.diagnostic().consecutive_bad, 1);
}

TEST(Health, FaultRequiresExplicitClearAndReacquisition)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.0 + 0.1 * i);
  }
  ASSERT_EQ(m.state(), HealthState::GLOBAL_TRACKING);

  m.raiseFault("ESTOP");
  EXPECT_EQ(m.state(), HealthState::LOST);
  EXPECT_STREQ(m.diagnostic().reason, "ESTOP");

  // 故障期间即使观测良好也不接受
  EXPECT_FALSE(m.observeGlobalPose(at(0, 0), true, 1.4));
  EXPECT_EQ(m.state(), HealthState::LOST);

  m.clearFault();
  EXPECT_EQ(m.state(), HealthState::DEGRADED) << "故障清除不等于恢复 TRACKING";
  EXPECT_STREQ(m.diagnostic().reason, "RECOVERING");

  // 必须重新累积好帧
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.5 + 0.1 * i);
  }
  EXPECT_EQ(m.state(), HealthState::GLOBAL_TRACKING);
}

TEST(Health, ResetClearsEverything)
{
  LocalizationHealthMonitor m(policy());
  m.observeOdom(true, 1.0);
  for (int i = 0; i < 3; ++i) {
    m.observeGlobalPose(at(0, 0), true, 1.0 + 0.1 * i);
  }
  ASSERT_EQ(m.state(), HealthState::GLOBAL_TRACKING);

  m.reset();
  EXPECT_EQ(m.state(), HealthState::UNINITIALIZED);
  EXPECT_FALSE(m.diagnostic().has_trusted_pose);
}

TEST(Health, ToStringCoversAllStates)
{
  EXPECT_STREQ(toString(HealthState::UNINITIALIZED), "UNINITIALIZED");
  EXPECT_STREQ(toString(HealthState::ODOM_ONLY), "ODOM_ONLY");
  EXPECT_STREQ(toString(HealthState::GLOBAL_TRACKING), "GLOBAL_TRACKING");
  EXPECT_STREQ(toString(HealthState::DEGRADED), "DEGRADED");
  EXPECT_STREQ(toString(HealthState::LOST), "LOST");
}
