// 双源融合：分歧时谁都不许用。
#include <gtest/gtest.h>
#include "nvwa_br_detector/logo_source_merge.hpp"
namespace {
using nvwa::detector::LogoSourcePick;
using nvwa::detector::LogoSourceSample;
using nvwa::detector::merge_logo_sources;

LogoSourceSample sample(double range_m, double stamp_s = 100.0, bool valid = true)
{
  LogoSourceSample s;
  s.present = true;
  s.valid = valid;
  s.stamp_s = stamp_s;
  s.range_m = range_m;
  s.yaw_err_rad = 0.01;
  s.score = 0.9;
  return s;
}
constexpr double NOW = 100.05;
constexpr double MAX_AGE = 0.10;
}  // namespace

TEST(LogoSourceMerge, BothMissingIsNone)
{
  const auto m = merge_logo_sources({}, {}, NOW, MAX_AGE);
  EXPECT_EQ(m.pick, LogoSourcePick::NONE);
  EXPECT_EQ(m.reason, "NO_FRESH_LOGO_SOURCE");
}

TEST(LogoSourceMerge, OnlyServoIsUsed)
{
  const auto m = merge_logo_sources(sample(0.60), {}, NOW, MAX_AGE);
  EXPECT_EQ(m.pick, LogoSourcePick::SERVO_2D);
  EXPECT_DOUBLE_EQ(m.chosen.range_m, 0.60);
}

TEST(LogoSourceMerge, OnlyPoseIsUsed)
{
  const auto m = merge_logo_sources({}, sample(0.60), NOW, MAX_AGE);
  EXPECT_EQ(m.pick, LogoSourcePick::POSE_3D);
  EXPECT_EQ(m.reason, "POSE_3D_ONLY");
}

// 单边过期不是冲突：机器人只是暂时没有那个源的证据。
TEST(LogoSourceMerge, StaleSideIsNotAConflict)
{
  const auto m = merge_logo_sources(sample(0.60), sample(0.90, 99.0), NOW, MAX_AGE);
  EXPECT_EQ(m.pick, LogoSourcePick::SERVO_2D);
  EXPECT_EQ(m.reason, "SERVO_2D_ONLY");
}

TEST(LogoSourceMerge, DisagreeingSourcesConflict)
{
  const auto m = merge_logo_sources(sample(0.60), sample(0.90), NOW, MAX_AGE, 0.10);
  EXPECT_EQ(m.pick, LogoSourcePick::CONFLICT);
  EXPECT_FALSE(m.chosen.present);           // 分歧时不许给出任何一个"可用样本"
  EXPECT_NEAR(m.relative_range_difference, 1.0 / 3.0, 1e-9);
}

TEST(LogoSourceMerge, AgreementWithinTolerancePicksServo)
{
  const auto m = merge_logo_sources(sample(0.600), sample(0.615), NOW, MAX_AGE, 0.10);
  EXPECT_EQ(m.pick, LogoSourcePick::SERVO_2D);
  EXPECT_EQ(m.reason, "SERVO_2D_AGREES");
}

// 边界：恰好等于容差不判冲突（<= 而非 <），避免阈值处抖动导致状态乱跳。
TEST(LogoSourceMerge, ExactlyAtToleranceIsAccepted)
{
  // 0.45 vs 0.50：差 0.05 / max 0.50 = 恰好 0.10，落在容差边界上。
  const auto m = merge_logo_sources(sample(0.450), sample(0.500), NOW, MAX_AGE, 0.10);
  EXPECT_EQ(m.pick, LogoSourcePick::SERVO_2D);
  EXPECT_NEAR(m.relative_range_difference, 0.10, 1e-12);
}

TEST(LogoSourceMerge, InvalidOrFutureStampsAreNotFresh)
{
  EXPECT_EQ(merge_logo_sources(sample(0.60, 100.0, /*valid=*/false), {}, NOW, MAX_AGE).pick,
            LogoSourcePick::NONE);
  // 时钟回跳：stamp 在未来 -> 不新鲜，不许当年轻数据用。
  EXPECT_EQ(merge_logo_sources(sample(0.60, 101.0), {}, NOW, MAX_AGE).pick,
            LogoSourcePick::NONE);
}
