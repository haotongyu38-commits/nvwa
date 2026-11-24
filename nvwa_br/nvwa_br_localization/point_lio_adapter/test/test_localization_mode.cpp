// 两种定位模式的规则回归测试（A03）。
//
// 这里守的是**安全语义**：纯里程计永远不许给速度；重定位失效时不许
// 自动降级成纯里程计运动控制；故障优先于一切。写错任何一条，
// 现场表现都是"车自己动了"或"车朝反方向走"。
#include <gtest/gtest.h>

#include "point_lio_adapter/localization_mode.hpp"

using nvwa::localization::HealthInput;
using nvwa::localization::LocalizationMode;
using nvwa::localization::LocalizationOutput;
using nvwa::localization::makeLocalizationOutput;
using nvwa::localization::toString;
using nvwa::localization::VelocityCommand;

namespace
{
HealthInput healthyGlobal()
{
  HealthInput h;
  h.odom_valid = true;
  h.global_pose_valid = true;
  h.global_pose_age_s = 0.05;
  h.max_global_pose_age_s = 0.5;
  h.navigation_active = true;
  h.velocity_cmd_fresh = true;
  return h;
}

VelocityCommand cmd(double vx, double vy, double wz)
{
  VelocityCommand c;
  c.vx = vx;
  c.vy = vy;
  c.wz = wz;
  c.fresh = true;
  return c;
}

const Eigen::Isometry3d kPose = Eigen::Isometry3d::Identity();
}  // namespace

TEST(LocalizationMode, OdomOnlyNeverSendsVelocity)
{
  HealthInput h;
  h.odom_valid = true;
  h.navigation_active = true;   // 即使 Nav2 在跑
  h.velocity_cmd_fresh = true;  // 即使指令新鲜

  const auto out = makeLocalizationOutput(
    LocalizationMode::ODOM_ONLY, kPose, h, cmd(0.5, 0.0, 0.2), 7);

  EXPECT_TRUE(out.pose_valid);
  EXPECT_FALSE(out.velocity_cmd_valid) << "纯里程计模式下上位机不许给底盘速度";
  EXPECT_DOUBLE_EQ(out.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.vy, 0.0);
  EXPECT_DOUBLE_EQ(out.wz, 0.0);
  EXPECT_EQ(out.observation_sequence, 7u);
}

TEST(LocalizationMode, OdomOnlyInvalidOdomMeansUnknown)
{
  HealthInput h;  // odom_valid = false
  const auto out = makeLocalizationOutput(
    LocalizationMode::ODOM_ONLY, kPose, h, cmd(0, 0, 0), 1);
  EXPECT_FALSE(out.pose_valid);
  EXPECT_STREQ(out.reason, "ODOM_INVALID");
}

TEST(LocalizationMode, GlobalInvalidDoesNotFallBackToOdomControl)
{
  HealthInput h = healthyGlobal();
  h.global_pose_valid = false;

  const auto out = makeLocalizationOutput(
    LocalizationMode::GLOBAL_RELOCALIZATION, kPose, h, cmd(0.8, 0, 0), 3);

  EXPECT_FALSE(out.pose_valid);
  EXPECT_FALSE(out.velocity_cmd_valid) << "重定位失效时禁止降级成纯里程计运动控制";
  EXPECT_DOUBLE_EQ(out.vx, 0.0) << "遗留速度必须清零";
  EXPECT_STREQ(out.reason, "GLOBAL_POSE_INVALID");
}

TEST(LocalizationMode, StaleGlobalPoseIsInvalid)
{
  HealthInput h = healthyGlobal();
  h.global_pose_age_s = 0.9;  // > max 0.5

  const auto out = makeLocalizationOutput(
    LocalizationMode::GLOBAL_RELOCALIZATION, kPose, h, cmd(0.8, 0, 0), 4);

  EXPECT_FALSE(out.pose_valid);
  EXPECT_FALSE(out.velocity_cmd_valid);
  EXPECT_STREQ(out.reason, "GLOBAL_POSE_STALE");
}

TEST(LocalizationMode, NavigationInactiveBlocksVelocityButKeepsPose)
{
  HealthInput h = healthyGlobal();
  h.navigation_active = false;

  const auto out = makeLocalizationOutput(
    LocalizationMode::GLOBAL_RELOCALIZATION, kPose, h, cmd(0.8, 0, 0), 5);

  EXPECT_TRUE(out.pose_valid) << "全局位姿仍然有效，只是不发速度";
  EXPECT_FALSE(out.velocity_cmd_valid);
  EXPECT_DOUBLE_EQ(out.vx, 0.0);
  EXPECT_STREQ(out.reason, "NAVIGATION_INACTIVE");
}

TEST(LocalizationMode, FreshCommandIsForwarded)
{
  const auto out = makeLocalizationOutput(
    LocalizationMode::GLOBAL_RELOCALIZATION, kPose, healthyGlobal(),
    cmd(0.75, -0.25, 0.5), 11);

  EXPECT_TRUE(out.pose_valid);
  EXPECT_TRUE(out.velocity_cmd_valid);
  EXPECT_DOUBLE_EQ(out.vx, 0.75);
  EXPECT_DOUBLE_EQ(out.vy, -0.25);
  EXPECT_DOUBLE_EQ(out.wz, 0.5);
  EXPECT_STREQ(out.reason, "");
}

TEST(LocalizationMode, StaleVelocityCommandIsBlocked)
{
  HealthInput h = healthyGlobal();
  h.velocity_cmd_fresh = false;

  const auto out = makeLocalizationOutput(
    LocalizationMode::GLOBAL_RELOCALIZATION, kPose, h, cmd(0.9, 0, 0), 12);

  EXPECT_TRUE(out.pose_valid);
  EXPECT_FALSE(out.velocity_cmd_valid);
  EXPECT_DOUBLE_EQ(out.vx, 0.0) << "不新鲜的指令不许发出去";
  EXPECT_STREQ(out.reason, "VELOCITY_STALE");
}

TEST(LocalizationMode, FaultOverridesEverything)
{
  HealthInput h = healthyGlobal();
  h.fault = true;

  for (auto mode : {LocalizationMode::ODOM_ONLY, LocalizationMode::GLOBAL_RELOCALIZATION}) {
    const auto out = makeLocalizationOutput(mode, kPose, h, cmd(1, 1, 1), 13);
    EXPECT_FALSE(out.pose_valid);
    EXPECT_FALSE(out.velocity_cmd_valid);
    EXPECT_STREQ(out.reason, "FAULT");
  }
}

TEST(LocalizationMode, ModeSwitchDoesNotCarryVelocity)
{
  // 先跑重定位导航，速度有效
  const auto nav = makeLocalizationOutput(
    LocalizationMode::GLOBAL_RELOCALIZATION, kPose, healthyGlobal(),
    cmd(0.8, 0.0, 0.3), 20);
  ASSERT_TRUE(nav.velocity_cmd_valid);

  // 切回纯里程计：同一份健康输入也不许把上一条速度带过去
  HealthInput h = healthyGlobal();
  const auto odom = makeLocalizationOutput(
    LocalizationMode::ODOM_ONLY, kPose, h, cmd(0.8, 0.0, 0.3), 21);

  EXPECT_FALSE(odom.velocity_cmd_valid);
  EXPECT_DOUBLE_EQ(odom.vx, 0.0);
  EXPECT_DOUBLE_EQ(odom.wz, 0.0);
}

TEST(LocalizationMode, ToStringCoversBothModes)
{
  EXPECT_STREQ(toString(LocalizationMode::ODOM_ONLY), "ODOM_ONLY");
  EXPECT_STREQ(toString(LocalizationMode::GLOBAL_RELOCALIZATION), "GLOBAL_RELOCALIZATION");
}
