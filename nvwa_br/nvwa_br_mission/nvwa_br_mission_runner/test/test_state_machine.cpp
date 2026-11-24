// 任务状态机：两轴迁移、终态、急停与恢复。
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/domain.hpp"
#include "nvwa_br_mission_runner/state_machine.hpp"

namespace nmr = nvwa::mission;

namespace
{
constexpr double kDuration = 180.0;

struct Fixture
{
  std::shared_ptr<nmr::ManualClock> src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match{src, kDuration};

  explicit Fixture(bool start = true)
  {
    if (start) {
      match.start();
    }
  }
};

nmr::GuardDecision allow() { return nmr::GuardDecision::allow(); }
}  // namespace

// ---------------------------------------------------------------------------
// 初始状态
// ---------------------------------------------------------------------------
TEST(StateMachineTest, StartsInSetupAndOk)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::SETUP);
  EXPECT_EQ(sm.health(), nmr::HealthState::OK);
  EXPECT_TRUE(sm.mission_active());
  EXPECT_FALSE(sm.terminated());
}

TEST(StateMachineTest, EnterCountTracksSetup)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  EXPECT_EQ(sm.enter_count(nmr::MissionPhase::SETUP), 1);
  EXPECT_EQ(sm.enter_count(nmr::MissionPhase::BUILD), 0);
}

// ---------------------------------------------------------------------------
// 守卫不可绕过
// ---------------------------------------------------------------------------
TEST(StateMachineTest, DeniedGuardDecisionBlocksTransition)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);

  // 守卫拒绝 -> 不迁移。这是整套设计的核心：
  // GuardDecision 的构造函数私有，做不到伪造一个 allowed=true。
  const auto denied = nmr::GuardDecision::deny("SOME_REASON", "不许");
  EXPECT_FALSE(sm.transition_to(nmr::MissionPhase::ACQUIRE, denied, "尝试"));
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::SETUP);
}

TEST(StateMachineTest, AllowedGuardDecisionPermitsTransition)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  EXPECT_TRUE(sm.transition_to(nmr::MissionPhase::ACQUIRE, allow(), "开始取料"));
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::ACQUIRE);
  EXPECT_EQ(sm.enter_count(nmr::MissionPhase::ACQUIRE), 1);
}

// ---------------------------------------------------------------------------
// 迁移表
// ---------------------------------------------------------------------------
TEST(PhaseTableTest, LegalPathsAreAllowed)
{
  using P = nmr::MissionPhase;
  const std::pair<P, P> legal[] = {
    {P::SETUP, P::ACQUIRE},
    {P::SETUP, P::BUILD},
    {P::ACQUIRE, P::TRANSFER},
    {P::ACQUIRE, P::BUILD},
    {P::TRANSFER, P::BUILD},
    {P::BUILD, P::PROTECTION_QUALIFIED},
    {P::BUILD, P::ACQUIRE},
    {P::BUILD, P::CONTINUE_BUILD},
    {P::PROTECTION_QUALIFIED, P::ACQUIRE_STONE},
    {P::PROTECTION_QUALIFIED, P::ACQUIRE},
    {P::PROTECTION_QUALIFIED, P::BUILD},
    {P::ACQUIRE_STONE, P::TRANSFER_STONE},
    {P::ACQUIRE_STONE, P::PROTECTION_QUALIFIED},
    {P::TRANSFER_STONE, P::PLACE_STONE},
    {P::PLACE_STONE, P::CONTINUE_BUILD},
    {P::PLACE_STONE, P::PROTECTION_QUALIFIED},
    {P::CONTINUE_BUILD, P::ACQUIRE},
  };
  for (const auto & [from, to] : legal) {
    EXPECT_TRUE(nmr::phase_transition_error(from, to).empty())
      << nmr::to_string(from) << " -> " << nmr::to_string(to) << " 应被允许";
  }
}

TEST(PhaseTableTest, IllegalPathsAreRejected)
{
  using P = nmr::MissionPhase;
  // 跳过必需的中间态一律拒绝：例如从 SETUP 直接去 PLACE_STONE
  // 意味着没取料、没建塔、没满足保护法则就去放石。
  EXPECT_FALSE(nmr::phase_transition_error(P::SETUP, P::PLACE_STONE).empty());
  EXPECT_FALSE(nmr::phase_transition_error(P::SETUP, P::ACQUIRE_STONE).empty());
  EXPECT_FALSE(nmr::phase_transition_error(P::TRANSFER, P::ACQUIRE).empty());
  EXPECT_FALSE(nmr::phase_transition_error(P::ACQUIRE_STONE, P::BUILD).empty());
  EXPECT_FALSE(nmr::phase_transition_error(P::PLACE_STONE, P::BUILD).empty());
}

TEST(PhaseTableTest, SelfTransitionIsIdempotent)
{
  using P = nmr::MissionPhase;
  // 行为树每 tick 都会重复请求当前阶段。拒掉会刷日志，所以同状态视为合法。
  EXPECT_TRUE(nmr::phase_transition_error(P::BUILD, P::BUILD).empty());
  EXPECT_TRUE(nmr::phase_transition_error(P::FINAL_SCORE, P::FINAL_SCORE).empty());
}

TEST(PhaseTableTest, FinalScoreIsTerminal)
{
  using P = nmr::MissionPhase;
  // 收尾之后不能再回去做任务（时间不会倒流）。
  EXPECT_FALSE(nmr::phase_transition_error(P::FINAL_SCORE, P::BUILD).empty());
  EXPECT_EQ(nmr::phase_transition_error(P::FINAL_SCORE, P::BUILD), "FINAL_SCORE_IS_TERMINAL");
  // 但急停仍可把它变成 STOPPED（人按下按钮时比赛可能已结束）。
  EXPECT_TRUE(nmr::phase_transition_error(P::FINAL_SCORE, P::STOPPED).empty());
}

TEST(HealthTableTest, TransitionsAreRestricted)
{
  using H = nmr::HealthState;
  EXPECT_TRUE(nmr::health_transition_error(H::OK, H::ESTOP).empty());
  EXPECT_TRUE(nmr::health_transition_error(H::OK, H::RECOVERING).empty());
  EXPECT_TRUE(nmr::health_transition_error(H::RECOVERING, H::OK).empty());
  EXPECT_TRUE(nmr::health_transition_error(H::ESTOP, H::RECOVERING).empty());

  // 急停不能直接回 OK：必须先经过恢复（确认位置与随载）。
  EXPECT_FALSE(nmr::health_transition_error(H::ESTOP, H::OK).empty());
  EXPECT_EQ(nmr::health_transition_error(H::ESTOP, H::OK), "ESTOP_MUST_RESET_TO_RECOVERING");

  // OK 不能凭空"离开"到别的健康态。
  EXPECT_EQ(nmr::health_transition_error(H::OK, H::TIME_UP), "");
}

TEST(HealthTableTest, TimeUpIsTerminal)
{
  using H = nmr::HealthState;
  EXPECT_FALSE(nmr::health_transition_error(H::TIME_UP, H::OK).empty());
  EXPECT_EQ(nmr::health_transition_error(H::TIME_UP, H::OK), "TIME_UP_IS_TERMINAL");
  EXPECT_FALSE(nmr::health_transition_error(H::TIME_UP, H::RECOVERING).empty());
  EXPECT_FALSE(nmr::health_transition_error(H::TIME_UP, H::ESTOP).empty());
}

// ---------------------------------------------------------------------------
// 状态机上的迁移
// ---------------------------------------------------------------------------
TEST(StateMachineTest, IllegalTransitionIsRecordedButNotApplied)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);

  // SETUP -> PLACE_STONE 非法。即便守卫放行也不迁移。
  EXPECT_FALSE(sm.transition_to(nmr::MissionPhase::PLACE_STONE, allow(), "跳步"));
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::SETUP);

  // 但"有人试图做非法迁移"这件事本身要被看见 —— 通常意味着行为树条件写错了。
  bool found = false;
  for (const auto & t : sm.history()) {
    if (std::string(t.axis) == "phase_blocked") {
      found = true;
      EXPECT_EQ(t.to, "PLACE_STONE");
    }
  }
  EXPECT_TRUE(found);
}

TEST(StateMachineTest, SelfTransitionDoesNotBumpEnterCount)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::ACQUIRE, allow(), "取料"));
  ASSERT_EQ(sm.enter_count(nmr::MissionPhase::ACQUIRE), 1);

  // 幂等请求：不迁移、不增加计数（否则"进入次数"会被每 tick 刷高，
  // 用它判断"是否在打转"就失效了）。
  EXPECT_FALSE(sm.transition_to(nmr::MissionPhase::ACQUIRE, allow(), "再来一次"));
  EXPECT_EQ(sm.enter_count(nmr::MissionPhase::ACQUIRE), 1);
}

TEST(StateMachineTest, HistoryKeepsRecentOnly)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  // 反复 BUILD <-> ACQUIRE，超过 MAX_HISTORY。
  for (int i = 0; i < 200; ++i) {
    sm.transition_to(nmr::MissionPhase::BUILD, allow(), "构建");
    sm.transition_to(nmr::MissionPhase::ACQUIRE, allow(), "取料");
  }
  // 历史有上限：一场比赛能攒几万条，而调试窗口只看最近几十条。
  EXPECT_LE(sm.history().size(), 64u);
  EXPECT_GT(sm.enter_count(nmr::MissionPhase::BUILD), 1);
}

TEST(StateMachineTest, PhaseAgeTracksClock)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  f.src->advance(5.0);
  EXPECT_NEAR(sm.phase_age_s(), 5.0, 1e-9);

  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::ACQUIRE, allow(), "取料"));
  EXPECT_NEAR(sm.phase_age_s(), 0.0, 1e-9);

  f.src->advance(3.0);
  EXPECT_NEAR(sm.phase_age_s(), 3.0, 1e-9);
}

// ---------------------------------------------------------------------------
// 时间到
// ---------------------------------------------------------------------------
TEST(StateMachineTest, TimeUpMovesToFinalScoreOnce)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::BUILD, allow(), "建塔"));

  f.src->advance(kDuration);
  // 第一次 update_health 触发收尾。
  EXPECT_TRUE(sm.update_health());
  EXPECT_EQ(sm.health(), nmr::HealthState::TIME_UP);
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::FINAL_SCORE);
  EXPECT_TRUE(sm.terminated());
  EXPECT_FALSE(sm.mission_active());

  // 第二次不再触发：收尾动作只该执行一次，不是每 tick 都执行。
  EXPECT_FALSE(sm.update_health());
}

TEST(StateMachineTest, BeforeExpiryNothingHappens)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  f.src->advance(kDuration - 0.5);
  EXPECT_FALSE(sm.update_health());
  EXPECT_EQ(sm.health(), nmr::HealthState::OK);
}

TEST(StateMachineTest, TerminatedMachineRejectsPhaseChanges)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  f.src->advance(kDuration);
  ASSERT_TRUE(sm.update_health());

  // 时间到之后不接受任何阶段迁移（终态本身除外）。
  EXPECT_FALSE(sm.transition_to(nmr::MissionPhase::BUILD, allow(), "还想建塔"));
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::FINAL_SCORE);
}

// ---------------------------------------------------------------------------
// 急停
// ---------------------------------------------------------------------------
TEST(StateMachineTest, EstopFromRunningTask)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::BUILD, allow(), "建塔"));

  sm.trigger_estop("操作员按钮");

  EXPECT_EQ(sm.health(), nmr::HealthState::ESTOP);
  // 急停时阶段也转 STOPPED：真的停了，不是"暂停一下继续"。
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::STOPPED);
  EXPECT_FALSE(sm.mission_active());
}

TEST(StateMachineTest, EstopIsIdempotent)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  sm.trigger_estop("第一次");
  const auto count_before = sm.history().size();
  sm.trigger_estop("第二次");
  // 重复触发不重复记录（每 tick 都可能采样到急停信号）。
  EXPECT_EQ(sm.history().size(), count_before);
  EXPECT_EQ(sm.health(), nmr::HealthState::ESTOP);
}

TEST(StateMachineTest, ResetEstopGoesToRecoveringNotOk)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  sm.trigger_estop("按钮");

  ASSERT_TRUE(sm.reset_estop("人工复位"));
  // 关键：复位后是 RECOVERING，不是 OK。
  // 急停之后手上可能还拿着件、车可能斜停在半路，必须先跑恢复。
  // 直接回 OK 会让行为树以为"刚才什么都没发生"，从原阶段继续 —— 而现场已经变了。
  EXPECT_EQ(sm.health(), nmr::HealthState::RECOVERING);
  EXPECT_FALSE(sm.mission_active());

  ASSERT_TRUE(sm.end_recovery("恢复完成"));
  EXPECT_EQ(sm.health(), nmr::HealthState::OK);
  EXPECT_TRUE(sm.mission_active());
}

TEST(StateMachineTest, ResetEstopFailsWhenNotInEstop)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  // 不在急停时"复位"是无意义操作，返回 false 而不是假装成功。
  EXPECT_FALSE(sm.reset_estop("误操作"));
  EXPECT_EQ(sm.health(), nmr::HealthState::OK);
}

TEST(StateMachineTest, CannotBeginRecoveryWhileEstopped)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  sm.trigger_estop("按钮");
  // 急停必须先人工复位，不能自动进入恢复。
  // 自动恢复意味着车可能在人还没看清现场时就自己动起来。
  EXPECT_FALSE(sm.begin_recovery("自动尝试"));
  EXPECT_EQ(sm.health(), nmr::HealthState::ESTOP);
}

TEST(StateMachineTest, RecoveryKeepsPhase)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::ACQUIRE, allow(), "取料"));
  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::BUILD, allow(), "建塔"));

  ASSERT_TRUE(sm.begin_recovery("视觉丢失"));
  // 两轴分离的核心收益：恢复期间阶段不丢。
  // 参考项目把 RETRY 塞进阶段枚举，这里会是 BUILD 消失、变成 RETRY。
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::BUILD);
  EXPECT_EQ(sm.health(), nmr::HealthState::RECOVERING);
  EXPECT_FALSE(sm.mission_active());

  ASSERT_TRUE(sm.end_recovery("恢复"));
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::BUILD);
  EXPECT_EQ(sm.health(), nmr::HealthState::OK);
  EXPECT_TRUE(sm.mission_active());
}

TEST(StateMachineTest, BeginRecoveryIsRejectedWhenAlreadyRecovering)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  ASSERT_TRUE(sm.begin_recovery("第一次"));
  EXPECT_FALSE(sm.begin_recovery("第二次"));
}

TEST(StateMachineTest, EstopDuringTimeUpKeepsTimeUp)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  f.src->advance(kDuration);
  ASSERT_TRUE(sm.update_health());
  ASSERT_EQ(sm.health(), nmr::HealthState::TIME_UP);

  // 时间到之后按下急停：TIME_UP 不能被覆盖，否则"比赛已结束"这个事实消失。
  sm.trigger_estop("太晚了");
  EXPECT_EQ(sm.health(), nmr::HealthState::TIME_UP);

  // 但急停本身要留痕，否则复盘时看不到"终场时有人按了按钮"。
  bool noted = false;
  for (const auto & t : sm.history()) {
    if (std::string(t.axis) == "health_note") {
      noted = true;
    }
  }
  EXPECT_TRUE(noted);
}

TEST(StateMachineTest, TimeUpDuringEstopKeepsStoppedPhase)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  sm.trigger_estop("按钮");
  ASSERT_EQ(sm.phase(), nmr::MissionPhase::STOPPED);

  f.src->advance(kDuration);
  ASSERT_TRUE(sm.update_health());
  EXPECT_EQ(sm.health(), nmr::HealthState::TIME_UP);
  // 急停中时间到：车真的停了比"走收尾流程"优先，阶段保持 STOPPED。
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::STOPPED);
}

// ---------------------------------------------------------------------------
// 摘要与复位
// ---------------------------------------------------------------------------
TEST(StateMachineTest, SummaryMentionsClockJumps)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);

  EXPECT_EQ(sm.summary().find("clock_jumps"), std::string::npos);

  f.src->set(-10.0);  // 时间回退
  f.match.elapsed_s();
  ASSERT_EQ(f.match.jump_count(), 1u);

  // 时钟跳变必须出现在摘要里：它会让 remaining 的可信度下降，
  // 而看摘要的人（现场调试）需要知道。
  EXPECT_NE(sm.summary().find("clock_jumps=1"), std::string::npos);
}

TEST(StateMachineTest, ResetReturnsToInitialState)
{
  Fixture f;
  nmr::MissionStateMachine sm(f.match);
  ASSERT_TRUE(sm.transition_to(nmr::MissionPhase::BUILD, allow(), "建塔"));
  sm.trigger_estop("按钮");

  sm.reset();
  EXPECT_EQ(sm.phase(), nmr::MissionPhase::SETUP);
  EXPECT_EQ(sm.health(), nmr::HealthState::OK);
  EXPECT_TRUE(sm.history().empty());
  EXPECT_EQ(sm.enter_count(nmr::MissionPhase::SETUP), 1);
  EXPECT_EQ(sm.enter_count(nmr::MissionPhase::BUILD), 0);
}
