// mission_domain 的可注入时钟与比赛时钟。
//
// 这一组测试的重点不是"能不能取到时间"，而是**时间异常时会不会说实话**：
// 时钟回退、NaN 时钟、预算不够，都必须被显式表达出来，而不是被夹成 0 悄悄放过。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/domain.hpp"

namespace nmr = nvwa::mission;

namespace
{
class ScriptedClock final : public nmr::ClockSource
{
public:
  explicit ScriptedClock(double value) : value_(value) {}
  double now_s() const override { return value_; }
  bool is_jumpable() const override { return true; }
  std::string name() const override { return "scripted"; }
  void set(double v) { value_ = v; }

private:
  double value_ = 0.0;
};

constexpr double kDuration = 180.0;
}  // namespace

// ---------------------------------------------------------------------------
// MatchClock 基本语义
// ---------------------------------------------------------------------------
TEST(MatchClockTest, UnstartedReportsFullDuration)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(1000.0);
  nmr::MatchClock match(clock_src, kDuration);

  EXPECT_FALSE(match.started());
  // 未开赛时 elapsed 为 0、remaining 是完整时长。这不是"没数据"，
  // 而是 setup 阶段的正确语义：比赛计时还没开始。
  EXPECT_DOUBLE_EQ(match.elapsed_s(), 0.0);
  EXPECT_DOUBLE_EQ(match.remaining_s(), kDuration);
  EXPECT_FALSE(match.expired());
}

TEST(MatchClockTest, StartThenElapsedTracksSource)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(1000.0);
  nmr::MatchClock match(clock_src, kDuration);

  match.start();
  EXPECT_DOUBLE_EQ(match.elapsed_s(), 0.0);

  clock_src->advance(42.5);
  EXPECT_DOUBLE_EQ(match.elapsed_s(), 42.5);
  EXPECT_DOUBLE_EQ(match.remaining_s(), kDuration - 42.5);
}

TEST(MatchClockTest, ExpiresExactlyAtDuration)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  clock_src->advance(kDuration - 0.001);
  EXPECT_FALSE(match.expired());

  clock_src->advance(0.001);
  // 恰好 180.0 就到期。与 V0 的 60 ms 同步门限同理：边界必须包含，
  // 否则"刚好卡在 180 秒"这个合法状态会在浮点上随机落到两侧。
  EXPECT_TRUE(match.expired());
  EXPECT_DOUBLE_EQ(match.remaining_s(), 0.0);
}

TEST(MatchClockTest, RemainingNeverNegative)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();
  clock_src->advance(kDuration + 500.0);

  // 超时很久之后 remaining 仍是 0，不是 -500。
  EXPECT_DOUBLE_EQ(match.remaining_s(), 0.0);
  EXPECT_TRUE(match.expired());
}

// ---------------------------------------------------------------------------
// 收尾余量（8.1.6a）
// ---------------------------------------------------------------------------
TEST(MatchClockTest, EndReserveDefaultsToRuleValue)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  // 默认取自 rules::MATCH.end_release_margin_s = 2.0。
  EXPECT_DOUBLE_EQ(match.end_reserve_s(), 2.0);
}

TEST(MatchClockTest, UsableRemainingSubtractsReserve)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  clock_src->advance(170.0);
  EXPECT_DOUBLE_EQ(match.remaining_s(), 10.0);
  // 8.1.6a：终局仍在接触/悬空不计分。所以"还能做动作"的时间是 10-2=8 秒，
  // 不是 10 秒。
  EXPECT_DOUBLE_EQ(match.usable_remaining_s(), 8.0);

  clock_src->advance(9.0);
  // 剩 1 秒 < 余量 2 秒 -> 可用时间为 0（但比赛还没结束）。
  EXPECT_DOUBLE_EQ(match.remaining_s(), 1.0);
  EXPECT_DOUBLE_EQ(match.usable_remaining_s(), 0.0);
  EXPECT_FALSE(match.expired());
}

TEST(MatchClockTest, ReserveMustBeSmallerThanDuration)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  // 余量 >= 时长会让 usable_remaining 恒为 0 -> 开局就放弃。这是配置错误，
  // 必须在构造期抛出来，而不是等到赛场上表现成"所有动作都来不及"。
  EXPECT_THROW(match.set_end_reserve_s(kDuration), std::invalid_argument);
  EXPECT_THROW(match.set_end_reserve_s(kDuration + 1.0), std::invalid_argument);
  EXPECT_THROW(match.set_end_reserve_s(-0.1), std::invalid_argument);
  EXPECT_THROW(match.set_end_reserve_s(std::nan("")), std::invalid_argument);
}

TEST(MatchClockTest, ZeroDurationIsRejected)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  EXPECT_THROW(nmr::MatchClock(clock_src, 0.0), std::invalid_argument);
  EXPECT_THROW(nmr::MatchClock(clock_src, -1.0), std::invalid_argument);
  EXPECT_THROW(nmr::MatchClock(clock_src, std::nan("")), std::invalid_argument);
}

TEST(MatchClockTest, NullClockSourceIsRejected)
{
  // 空时钟源会让 elapsed() 在运行期崩。构造期就拒。
  EXPECT_THROW(nmr::MatchClock(nullptr, kDuration), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// 时间回退（use_sim_time 重置 / bag 循环）
// ---------------------------------------------------------------------------
TEST(MatchClockTest, BackwardJumpIsRecordedNotHidden)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(100.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  clock_src->advance(50.0);  // 到 150
  EXPECT_DOUBLE_EQ(match.elapsed_s(), 50.0);
  EXPECT_EQ(match.jump_count(), 0u);

  // 仿真时间重置：读数回到 10。真实过去了多久**未知**，
  // 但"发生了一次回退"是确定的，必须被记录。
  clock_src->set(10.0);
  (void)match.elapsed_s();

  EXPECT_EQ(match.jump_count(), 1u);
  EXPECT_DOUBLE_EQ(match.last_jump_s(), 140.0);   // 150 -> 10
  EXPECT_DOUBLE_EQ(match.last_jump_at_s(), 10.0);
}

TEST(MatchClockTest, ElapsedClampsToZeroOnBackwardJump)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(100.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  clock_src->advance(50.0);
  clock_src->set(10.0);  // 回到开赛前的读数

  // elapsed 被夹到 0（不返回负数），但回退已经通过 jump_count 暴露。
  // 夹 0 只是防止负数进入下游比较，不代表"时间没退"。
  EXPECT_DOUBLE_EQ(match.elapsed_s(), 0.0);
  EXPECT_EQ(match.jump_count(), 1u);
  // 夹 0 之后 remaining 变回满时长。**这时的 remaining 不可信** ——
  // 所以消费方必须查 jump_count()，这也是 summary() 会带 clock_jumps 的原因。
  EXPECT_DOUBLE_EQ(match.remaining_s(), kDuration);
}

TEST(MatchClockTest, MultipleJumpsAccumulateCount)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  clock_src->advance(10.0);
  // **必须真的读一次**：回退检测是采样式的，high_water 只在 read_now_s() 里更新。
  // 不读就等于"没人看过 10 这个时刻"，之后回到 5 也不会被判成回退。
  // 这不是缺陷，是任何采样式看门狗都有的性质；测试里必须显式表达，
  // 否则会误以为"回退检测漏了"。
  (void)match.elapsed_s();
  ASSERT_EQ(match.jump_count(), 0u);

  clock_src->set(5.0);
  (void)match.elapsed_s();          // 5 < 10 -> 第 1 次回退
  ASSERT_EQ(match.jump_count(), 1u);

  clock_src->advance(20.0);         // 25，已追平并超过 10
  (void)match.elapsed_s();
  ASSERT_EQ(match.jump_count(), 1u);  // 追平不算新事件

  clock_src->set(1.0);
  (void)match.elapsed_s();          // 1 < 25 -> 第 2 次回退
  EXPECT_EQ(match.jump_count(), 2u);
  EXPECT_DOUBLE_EQ(match.last_jump_s(), 24.0);  // 25 -> 1
}

TEST(MatchClockTest, SustainedLagCountsAsOneJumpEvent)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();
  clock_src->advance(100.0);
  (void)match.elapsed_s();

  clock_src->set(10.0);
  // 时钟落后期间连续读 20 次。这仍然是**一次**时间重置，不是 20 次。
  // 若按"每次读 +1"统计，jump_count 就变成"落后时被读了多少次"，
  // 既与事实无关，又会让一场比赛攒出成千上万。
  for (int i = 0; i < 20; ++i) {
    (void)match.elapsed_s();
  }
  EXPECT_EQ(match.jump_count(), 1u);
  EXPECT_DOUBLE_EQ(match.last_jump_s(), 90.0);  // 100 -> 10

  // 追平之后再次回退，才算第二次事件。
  clock_src->advance(100.0);  // 110
  (void)match.elapsed_s();
  EXPECT_EQ(match.jump_count(), 1u);
  clock_src->set(50.0);
  (void)match.elapsed_s();  // 50 < 110
  EXPECT_EQ(match.jump_count(), 2u);
}

TEST(MatchClockTest, ForwardMonotonicClockNeverRecordsJump)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(7.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  for (int i = 0; i < 50; ++i) {
    clock_src->advance(0.5);
    (void)match.elapsed_s();
    (void)match.remaining_s();
  }
  EXPECT_EQ(match.jump_count(), 0u);
}

// ---------------------------------------------------------------------------
// 异常时钟
// ---------------------------------------------------------------------------
TEST(MatchClockTest, NaNClockThrowsInsteadOfReturningGarbage)
{
  auto clock_src = std::make_shared<ScriptedClock>(std::numeric_limits<double>::quiet_NaN());
  nmr::MatchClock match(clock_src, kDuration);

  // 时钟给 NaN 时**不能**返回任何数字。返回 NaN 会让 expired()（NaN>=x 恒 false）
  // 变成"永远没到时间"，比赛永远不结束；返回 0 会让比赛时间凭空倒退。
  // 唯一诚实的做法是抛出来，让上层知道"当前时刻不可观测"。
  EXPECT_THROW(match.start(), std::runtime_error);
}

TEST(MatchClockTest, InfiniteClockThrows)
{
  auto clock_src = std::make_shared<ScriptedClock>(std::numeric_limits<double>::infinity());
  nmr::MatchClock match(clock_src, kDuration);
  EXPECT_THROW(match.start(), std::runtime_error);
}

// ---------------------------------------------------------------------------
// affordable（时间预算）
// ---------------------------------------------------------------------------
TEST(MatchClockTest, AffordableChecksTimeoutPlusPostCheck)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  nmr::ActionBudget budget;
  budget.timeout_s = 5.0;
  budget.post_check_window_s = 1.0;
  budget.end_reserve_s = 2.0;
  EXPECT_DOUBLE_EQ(budget.total_s(), 8.0);

  clock_src->advance(kDuration - 9.0);  // remaining 9, usable 7
  EXPECT_FALSE(match.affordable(budget));  // 7 < 8

  clock_src->advance(1.0);  // remaining 8, usable 6
  EXPECT_FALSE(match.affordable(budget));
}

TEST(MatchClockTest, AffordableAcceptsExactBoundary)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  nmr::ActionBudget budget;
  budget.timeout_s = 5.0;
  budget.post_check_window_s = 1.0;
  budget.end_reserve_s = 2.0;  // 合计 8

  clock_src->advance(kDuration - 8.0);  // remaining 8, usable 6
  // !== 是刻意用 == 断言的边界：反过来说，恰好够就必须允许，
  // 否则"刚好来得及"的合法动作会被随机拒掉。
  EXPECT_DOUBLE_EQ(match.usable_remaining_s(), 6.0);
  nmr::ActionBudget exact;
  exact.timeout_s = 4.0;
  exact.post_check_window_s = 2.0;
  exact.end_reserve_s = 0.0;  // 合计 6 = usable
  EXPECT_TRUE(match.affordable(exact));
}

TEST(MatchClockTest, NegativeBudgetIsNeverAffordable)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);
  match.start();

  nmr::ActionBudget budget;
  budget.timeout_s = -1.0;
  // 负预算恒不可负担。如果按"剩余 >= total"算，-1 会让 total 变小，
  // 于是配置错误反而更容易通过 —— 必须显式拒。
  EXPECT_FALSE(match.affordable(budget));
}

TEST(MatchClockTest, UnstartedClockIsAlwaysAffordable)
{
  auto clock_src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(clock_src, kDuration);

  nmr::ActionBudget budget;
  budget.timeout_s = 1000.0;  // 比整场还长
  // setup 阶段（4.1.1 的 60 秒）不属于比赛时间，用比赛时钟去卡它是错的。
  EXPECT_TRUE(match.affordable(budget));
}

// ---------------------------------------------------------------------------
// Deadline
// ---------------------------------------------------------------------------
TEST(DeadlineTest, ExpiresAfterTimeout)
{
  nmr::Deadline d(100.0, 3.0);
  EXPECT_DOUBLE_EQ(d.deadline_s(), 103.0);
  EXPECT_FALSE(d.expired(102.9));
  EXPECT_TRUE(d.expired(103.0));  // 边界包含
  EXPECT_TRUE(d.expired(105.0));
  EXPECT_DOUBLE_EQ(d.remaining_s(102.0), 1.0);
  EXPECT_DOUBLE_EQ(d.elapsed_s(102.0), 2.0);
  // 超时后 remaining 为负（表示超了多久），不夹 0 —— 调用方需要知道超了多少。
  EXPECT_DOUBLE_EQ(d.remaining_s(105.0), -2.0);
}

TEST(DeadlineTest, ZeroTimeoutIsExpiredAtAndAfterStart)
{
  nmr::Deadline d(50.0, 0.0);
  EXPECT_TRUE(d.expired(50.0));   // 恰好在开始时刻就已到期
  EXPECT_TRUE(d.expired(50.001));
  // 但"开始之前"不算到期：now 早于 started_at 说明这件事还没开始，
  // 而不是"已经超时了"。这条一开始写成了 EXPECT_TRUE，是测试本身写错了
  // （逻辑上 49 < 50 不该算过期），已改正。
  EXPECT_FALSE(d.expired(49.0));
}

TEST(DeadlineTest, NegativeTimeoutIsImmediatelyExpired)
{
  // 负超时是配置错误。按 elapsed >= deadline 算它恒真 -> 恒过期，
  // 于是"配错了"表现为"立刻超时"，比恒不过期安全（后者会让动作永挂）。
  nmr::Deadline d(50.0, -1.0);
  EXPECT_TRUE(d.expired(50.0));
}

TEST(DeadlineTest, FractionIsClamped)
{
  nmr::Deadline d(0.0, 4.0);
  EXPECT_DOUBLE_EQ(d.fraction(0.0), 0.0);
  EXPECT_DOUBLE_EQ(d.fraction(2.0), 0.5);
  EXPECT_DOUBLE_EQ(d.fraction(4.0), 1.0);
  EXPECT_DOUBLE_EQ(d.fraction(10.0), 1.0);  // 不返回 2.5
  EXPECT_DOUBLE_EQ(d.fraction(-5.0), 0.0);  // 时钟回退时不返回负数

  nmr::Deadline zero(0.0, 0.0);
  EXPECT_DOUBLE_EQ(zero.fraction(0.0), 1.0);
}
