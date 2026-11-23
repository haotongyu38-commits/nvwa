// PID 单测：把"符号、边界、失败路径"钉死。
//
// 这些用例针对的都是真实会发生的坏情况：dt 抖动、积分饱和、死区蠕移、
// 微分项符号写反（正反馈）。任何一条退化成"看起来能跑"，实机都会抖或冲。
#include <gtest/gtest.h>

#include <cmath>

#include "nvwa_tr_servo/pid.hpp"

using nvwa::servo::Pid;
using nvwa::servo::PidConfig;

namespace
{
PidConfig make_config()
{
  PidConfig config;
  config.kp = 1.0;
  config.ki = 0.0;
  config.kd = 0.0;
  config.out_limit = 10.0;
  config.deadband = 0.0;
  config.i_limit = 5.0;
  config.d_filter_hz = 0.0;
  config.slew_limit_per_s = 0.0;
  config.max_dt_s = 0.2;
  return config;
}
}  // namespace

TEST(PidTest, ProportionalOnlyScalesLinearly)
{
  Pid pid(make_config());
  EXPECT_NEAR(pid.update(2.0, 0.05), 2.0, 1e-9);
  EXPECT_NEAR(pid.update(-3.0, 0.05), -3.0, 1e-9);
}

TEST(PidTest, OutputIsClampedToLimit)
{
  Pid pid(make_config());
  EXPECT_NEAR(pid.update(100.0, 0.05), 10.0, 1e-9);
  EXPECT_NEAR(pid.update(-100.0, 0.05), -10.0, 1e-9);
}

TEST(PidTest, IntegralStopsGrowingWhenSaturated)
{
  PidConfig config = make_config();
  config.kp = 0.0;
  config.ki = 1.0;
  Pid pid(config);
  // 持续大误差：输出被限幅后不应继续积分（条件积分）
  for (int index = 0; index < 100; ++index) {
    pid.update(50.0, 0.05);
  }
  EXPECT_LE(std::fabs(pid.i_term()), 5.0 + 1e-9);
  EXPECT_NEAR(pid.update(50.0, 0.05), 5.0, 1e-6);
}

TEST(PidTest, DeadbandForcesZeroAndClearsIntegral)
{
  PidConfig config = make_config();
  config.ki = 2.0;
  config.deadband = 0.5;
  Pid pid(config);
  pid.update(3.0, 0.05);            // 先积累一点积分
  EXPECT_GT(std::fabs(pid.i_term()), 0.0);
  const double output = pid.update(0.2, 0.05);  // 进入死区
  EXPECT_DOUBLE_EQ(output, 0.0);
  EXPECT_DOUBLE_EQ(pid.i_term(), 0.0);
}

TEST(PidTest, DerivativeOpposesConvergingError)
{
  // 误差在收敛（2.0 -> 1.0）时，微分项必须**减小**输出（阻尼）。
  // 若符号写反会变成正反馈：越接近目标越猛，实机表现为振荡。
  PidConfig config = make_config();
  config.kp = 1.0;
  config.kd = 0.5;
  config.d_filter_hz = 0.0;
  Pid pid(config);
  pid.update(2.0, 0.1);
  const double output = pid.update(1.0, 0.1);
  EXPECT_LT(output, 1.0) << "微分项应与比例项反号（阻尼）";
}

TEST(PidTest, InvalidDtKeepsIntegralUntouched)
{
  PidConfig config = make_config();
  config.kp = 0.0;
  config.ki = 1.0;
  Pid pid(config);
  pid.update(1.0, 0.05);
  const double integral_before = pid.i_term();
  // dt=0 与 dt 超限都不允许积分（丢帧时用错误 dt 积分会把积分项打满）
  pid.update(1.0, 0.0);
  pid.update(1.0, 5.0);
  EXPECT_DOUBLE_EQ(pid.i_term(), integral_before);
}

TEST(PidTest, SlewLimitBoundsPerStepChange)
{
  PidConfig config = make_config();
  config.slew_limit_per_s = 2.0;
  Pid pid(config);
  // 首帧从 0 起步，斜率限制**同样生效**：只允许变化 2.0 * 0.1 = 0.2
  EXPECT_NEAR(pid.update(10.0, 0.1), 0.2, 1e-9);
  // 目标反向时同样只允许 0.2 的变化：0.2 -> 0.0
  EXPECT_NEAR(pid.update(-10.0, 0.1), 0.0, 1e-9);
}

TEST(PidTest, ResetClearsState)
{
  PidConfig config = make_config();
  config.ki = 1.0;
  Pid pid(config);
  pid.update(3.0, 0.1);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.i_term(), 0.0);
  EXPECT_DOUBLE_EQ(pid.d_term(), 0.0);
}
