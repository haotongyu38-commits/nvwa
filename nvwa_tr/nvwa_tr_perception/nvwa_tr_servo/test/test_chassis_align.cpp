// M7：四舵轮对位阶段控制器测试。
//
// 覆盖清单验收用例：
// 1. 粗旋转 -> 平移 -> 精调 -> 完成的阶段推进；
// 2. 不支持横移（supports_omni=false）时 vy 恒为 0（旋转+前进降级）；
// 3. 支持横移时 vy 按误差输出；
// 4. 目标丢失 / 障碍物进入停止距离 / 超时 -> 零速 + reason。
#include <gtest/gtest.h>

#include <limits>

#include "nvwa_tr_servo/chassis_align.hpp"

namespace
{
using nvwa::servo::AlignConfig;
using nvwa::servo::AlignInput;
using nvwa::servo::AlignOutput;
using nvwa::servo::AlignPhase;
using nvwa::servo::ChassisAlignController;

AlignConfig config()
{
  AlignConfig config;
  config.supports_omni = true;
  config.rotate_deadband_rad = 0.05;
  config.translate_deadband_m = 0.02;
  config.fine_deadband_m = 0.005;
  config.stop_distance_m = 0.15;
  config.timeout_s = 10.0;
  config.yaw_gain = 1.0;
  config.translate_gain = 1.0;
  return config;
}

AlignInput input(double dx, double dy, double dyaw, double now)
{
  AlignInput input;
  input.dx_m = dx;
  input.dy_m = dy;
  input.dyaw_rad = dyaw;
  input.target_valid = true;
  input.obstacle_distance_m = std::numeric_limits<double>::infinity();
  input.stamp_s = now;
  return input;
}

class ChassisAlignTest : public ::testing::Test
{
};

TEST_F(ChassisAlignTest, StageProgressionToDone)
{
  ChassisAlignController controller(config());
  double now = 0.0;

  // 大偏航：ROTATE，只转不前进。逆时针误差（正）-> 顺时针转（负 wz，ROS 约定）。
  const AlignOutput rotate = controller.update(input(0.5, 0.0, 0.5, now), now);
  EXPECT_EQ(rotate.phase, AlignPhase::kRotate);
  EXPECT_DOUBLE_EQ(rotate.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(rotate.vy_mps, 0.0);
  EXPECT_LT(rotate.wz_radps, 0.0);

  // 偏航对正、还有距离：TRANSLATE，前进。
  const AlignOutput translate = controller.update(input(0.10, 0.0, 0.0, now), now);
  EXPECT_EQ(translate.phase, AlignPhase::kTranslate);
  EXPECT_GT(translate.vx_mps, 0.0);

  // 逼近：FINE。
  const AlignOutput fine = controller.update(input(0.01, 0.0, 0.0, now), now);
  EXPECT_EQ(fine.phase, AlignPhase::kFine);

  // 到位：DONE。
  const AlignOutput done = controller.update(input(0.002, 0.0, 0.0, now), now);
  EXPECT_EQ(done.phase, AlignPhase::kDone);
  EXPECT_TRUE(done.done);
  EXPECT_DOUBLE_EQ(done.vx_mps, 0.0);
}

TEST_F(ChassisAlignTest, NonOmniKeepsVyZero)
{
  AlignConfig cfg = config();
  cfg.supports_omni = false;
  ChassisAlignController controller(cfg);
  const double now = 0.0;
  // 偏航对正、y 有误差：进入 TRANSLATE，但 vy 恒 0。
  const AlignOutput translate = controller.update(input(0.10, 0.08, 0.0, now), now);
  EXPECT_EQ(translate.phase, AlignPhase::kTranslate);
  EXPECT_GT(translate.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(translate.vy_mps, 0.0);
}

TEST_F(ChassisAlignTest, OmniOutputsVy)
{
  ChassisAlignController controller(config());
  const double now = 0.0;
  const AlignOutput translate = controller.update(input(0.10, 0.08, 0.0, now), now);
  EXPECT_EQ(translate.phase, AlignPhase::kTranslate);
  EXPECT_GT(translate.vy_mps, 0.0);
}

TEST_F(ChassisAlignTest, TargetLostStops)
{
  ChassisAlignController controller(config());
  const double now = 0.0;
  controller.update(input(0.5, 0.0, 0.5, now), now);
  AlignInput lost = input(0.5, 0.0, 0.5, now);
  lost.target_valid = false;
  const AlignOutput output = controller.update(lost, now);
  EXPECT_FALSE(output.done);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(output.wz_radps, 0.0);
  EXPECT_EQ(output.reason, "TARGET_LOST");
}

TEST_F(ChassisAlignTest, ObstacleStops)
{
  ChassisAlignController controller(config());
  const double now = 0.0;
  AlignInput danger = input(0.5, 0.0, 0.5, now);
  danger.obstacle_distance_m = 0.10;  // < stop_distance 0.15
  const AlignOutput output = controller.update(danger, now);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_EQ(output.reason, "OBSTACLE_STOP");
}

TEST_F(ChassisAlignTest, TimeoutStops)
{
  AlignConfig cfg = config();
  cfg.timeout_s = 0.1;
  ChassisAlignController controller(cfg);
  controller.update(input(0.5, 0.0, 0.5, 0.0), 0.0);
  // 超过 timeout 后仍在对位：TIMEOUT 停车。
  const AlignOutput output = controller.update(input(0.5, 0.0, 0.5, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_EQ(output.reason, "TIMEOUT");
}
}  // namespace
