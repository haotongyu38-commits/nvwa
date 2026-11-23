// M7：速度仲裁器测试。
//
// 覆盖清单验收用例：
// 1. 高优先级压制低优先级（ESTOP > REMOTE > ALIGN > NAV）；
// 2. 急停恒零速（engaged=false，active_source=ESTOP）；
// 3. 请求过期 -> 失联 -> 让给更低优先级或零速；
// 4. 无有效请求 -> 零速、engaged=false。
#include <gtest/gtest.h>

#include "nvwa_velocity_arbiter/velocity_arbiter.hpp"

namespace
{
using nvwa::navigation::VelocityArbiter;
using nvwa::navigation::VelocityOutput;
using nvwa::navigation::VelocityPriority;
using nvwa::navigation::VelocityRequest;

VelocityRequest make(
  VelocityPriority priority, double vx, double vy, double wz, double stamp)
{
  VelocityRequest request;
  request.priority = priority;
  request.vx_mps = vx;
  request.vy_mps = vy;
  request.wz_radps = wz;
  request.stamp_s = stamp;
  request.source = "src";
  return request;
}

class VelocityArbiterTest : public ::testing::Test
{
protected:
  VelocityArbiter arbiter_;
};

TEST_F(VelocityArbiterTest, HigherPriorityWins)
{
  const double now = 10.0;
  arbiter_.request(make(VelocityPriority::kNav, 0.5, 0.0, 0.0, now), now);
  arbiter_.request(make(VelocityPriority::kAlign, 0.2, 0.1, 0.3, now), now);

  const VelocityOutput output = arbiter_.resolve(now);
  ASSERT_TRUE(output.engaged);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.2);
  EXPECT_DOUBLE_EQ(output.vy_mps, 0.1);
  EXPECT_DOUBLE_EQ(output.wz_radps, 0.3);
  EXPECT_EQ(output.active_source, "ALIGN");
}

TEST_F(VelocityArbiterTest, EstopOverridesEverything)
{
  const double now = 10.0;
  arbiter_.request(make(VelocityPriority::kNav, 0.5, 0.0, 0.0, now), now);
  arbiter_.request(make(VelocityPriority::kRemote, 0.4, 0.0, 0.0, now), now);
  arbiter_.set_estop(true);

  const VelocityOutput output = arbiter_.resolve(now);
  EXPECT_FALSE(output.engaged);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_EQ(output.active_source, "ESTOP");
}

TEST_F(VelocityArbiterTest, StaleRequestFallsThrough)
{
  arbiter_.request_timeout_s = 0.5;
  const double now = 10.0;
  arbiter_.request(make(VelocityPriority::kAlign, 0.2, 0.0, 0.0, /*stale*/ now - 1.0), now);
  arbiter_.request(make(VelocityPriority::kNav, 0.7, 0.0, 0.0, now), now);

  const VelocityOutput output = arbiter_.resolve(now);
  ASSERT_TRUE(output.engaged);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.7);
  EXPECT_EQ(output.active_source, "NAV");
}

TEST_F(VelocityArbiterTest, NoRequestMeansZeroSpeed)
{
  const VelocityOutput output = arbiter_.resolve(10.0);
  EXPECT_FALSE(output.engaged);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(output.vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(output.wz_radps, 0.0);
  EXPECT_TRUE(output.active_source.empty());
}
}  // namespace

// ---------------------------------------------------------------------------
// 伺服请求 -> 仲裁请求（整改：视觉不再直接发 cmd_vel）
// ---------------------------------------------------------------------------
TEST(AlignCommandTest, DisengagedBecomesZeroAlertingRequest) {
  nvwa::navigation::AlignCommand command;
  command.engaged = false;
  command.vx_mps = 0.3;  // 控制器残留的输出：未 engaged 时**不许**透传
  command.wz_radps = 0.2;

  const auto request = nvwa::navigation::make_align_request(command);
  EXPECT_EQ(request.priority, nvwa::navigation::VelocityPriority::kAlign);
  EXPECT_DOUBLE_EQ(request.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(request.wz_radps, 0.0);
}

TEST(AlignCommandTest, EngagedIsPassedThroughWithPriority) {
  nvwa::navigation::AlignCommand command;
  command.engaged = true;
  command.vx_mps = 0.12;
  command.vy_mps = -0.03;
  command.wz_radps = 0.4;
  command.stamp_s = 7.5;
  command.yaw_err_rad = 0.05;
  command.range_m = 0.8;

  const auto request = nvwa::navigation::make_align_request(command);
  EXPECT_EQ(request.priority, nvwa::navigation::VelocityPriority::kAlign);
  EXPECT_DOUBLE_EQ(request.vx_mps, 0.12);
  EXPECT_DOUBLE_EQ(request.vy_mps, -0.03);
  EXPECT_DOUBLE_EQ(request.wz_radps, 0.4);
  EXPECT_DOUBLE_EQ(request.stamp_s, 7.5);
  EXPECT_DOUBLE_EQ(request.yaw_err_rad, 0.05);
  EXPECT_DOUBLE_EQ(request.range_m, 0.8);
}

TEST(AlignCommandTest, AlignRequestYieldsToRemote) {
  nvwa::navigation::VelocityArbiter arbiter;
  nvwa::navigation::AlignCommand command;
  command.engaged = true;
  command.vx_mps = 0.3;
  command.stamp_s = 10.0;
  arbiter.request(nvwa::navigation::make_align_request(command), 10.0);

  nvwa::navigation::VelocityRequest remote;
  remote.priority = nvwa::navigation::VelocityPriority::kRemote;
  remote.vx_mps = 0.0;  // 遥控明确要求停下
  remote.stamp_s = 10.0;
  arbiter.request(remote, 10.0);

  const auto output = arbiter.resolve(10.0);
  EXPECT_TRUE(output.engaged);
  // 遥控优先级高于对位：即使对位想动，也必须听遥控的"停"。
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_EQ(output.active_source, "REMOTE");
}
