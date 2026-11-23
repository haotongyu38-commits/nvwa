#include "nvwa_align_request_bridge/align_command.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace
{
nvwa_interfaces::msg::ServoVelocity make_message(bool engaged, float vx, float wz)
{
  nvwa_interfaces::msg::ServoVelocity message;
  message.engaged = engaged;
  message.vx_mps = vx;
  message.wz_radps = wz;
  message.yaw_err_rad = 0.1F;
  message.range_m = 0.9F;
  message.header.stamp.sec = 12;
  message.header.stamp.nanosec = 500000000U;
  return message;
}
}  // namespace

TEST(AlignCommand, UsesHeaderStampNotReceiveTime) {
  const auto message = make_message(true, 0.2F, 0.3F);
  const auto command = nvwa::navigation::to_align_command(message, 99.0);
  // 头部时间戳有效时必须用**观测/控制时刻**，不能用节点收到消息的时刻。
  EXPECT_DOUBLE_EQ(command.stamp_s, 12.5);
  EXPECT_TRUE(command.engaged);
  // msg 里是 float32：转成 double 后 0.2 会变成 0.20000000298...，
  // 所以这里必须按 float 精度比较，不能拿 DOUBLE_EQ 直接怼。
  EXPECT_NEAR(command.vx_mps, 0.2, 1e-6);
  EXPECT_NEAR(command.wz_radps, 0.3, 1e-6);
}

TEST(AlignCommand, FallsBackToLocalClockOnlyWithoutHeaderStamp) {
  auto message = make_message(true, 0.2F, 0.3F);
  message.header.stamp.sec = 0;
  message.header.stamp.nanosec = 0U;
  const auto command = nvwa::navigation::to_align_command(message, 42.0);
  EXPECT_DOUBLE_EQ(command.stamp_s, 42.0);
}

TEST(AlignCommand, NonFiniteVelocityIsZeroedNotPropagated) {
  auto message = make_message(true, 0.0F, 0.0F);
  message.vx_mps = std::nanf("");
  message.wz_radps = INFINITY;
  const auto command = nvwa::navigation::to_align_command(message, 1.0);
  EXPECT_DOUBLE_EQ(command.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(command.wz_radps, 0.0);
}

TEST(AlignCommand, DisengagedMessageStillProducesZeroRequest) {
  const auto message = make_message(false, 0.5F, 0.5F);
  const auto request = nvwa::navigation::make_align_request(
    nvwa::navigation::to_align_command(message, 1.0));
  EXPECT_EQ(request.priority, nvwa::navigation::VelocityPriority::kAlign);
  EXPECT_DOUBLE_EQ(request.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(request.wz_radps, 0.0);
}
