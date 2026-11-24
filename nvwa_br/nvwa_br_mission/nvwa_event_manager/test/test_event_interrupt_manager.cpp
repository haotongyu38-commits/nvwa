#include "nvwa_event_manager/event_interrupt_manager.hpp"

#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

using nvwa::mission::EventInterruptManager;
using nvwa::mission::EventPriority;
using nvwa::mission::EventSignal;
using nvwa::mission::LogicalState;
using nvwa::mission::MissionState;
using nvwa::mission::SchedulerConfig;
using nvwa::mission::SubmitStatus;

namespace
{
EventSignal make_signal(
  const std::string & code, double stamp_s, EventPriority priority = EventPriority::kNormal)
{
  EventSignal signal;
  signal.code = code;
  signal.key = code;
  signal.priority = priority;
  signal.stamp_s = stamp_s;
  signal.confidence = 0.9;
  return signal;
}

SchedulerConfig make_config()
{
  SchedulerConfig config;
  config.hysteresis_frames = 3;
  config.dedupe_window_s = 0.02;   // 相机 10 Hz（0.1 s 一帧）下的回声窗口
  config.stale_window_s = 0.5;
  config.cooldown_s = 5.0;
  config.max_priority = EventPriority::kHigh;
  config.max_pending = 4;
  return config;
}

/// 按 10 Hz（0.1 s 一帧）连续提交 N 帧。
constexpr double kFramePeriodS = 0.1;

SubmitStatus feed(EventInterruptManager & manager, const EventSignal & base, int frames, double start_s)
{
  SubmitStatus last = SubmitStatus::kInvalid;
  for (int index = 0; index < frames; ++index) {
    EventSignal signal = base;
    signal.stamp_s = start_s + static_cast<double>(index) * kFramePeriodS;
    last = manager.submit(signal, signal.stamp_s).status;
  }
  return last;
}
}  // namespace

TEST(EventInterruptManager, RejectsInvalidSignals) {
  EventInterruptManager manager(make_config());

  EventSignal no_code = make_signal("", 1.0);
  EXPECT_EQ(manager.submit(no_code, 1.0).status, SubmitStatus::kInvalid);

  EventSignal nan_stamp = make_signal("TOWER_LEANING", 0.0);
  nan_stamp.stamp_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(manager.submit(nan_stamp, 1.0).status, SubmitStatus::kInvalid);

  EventSignal bad_confidence = make_signal("TOWER_LEANING", 2.0);
  bad_confidence.confidence = 1.5;
  EXPECT_EQ(manager.submit(bad_confidence, 2.0).status, SubmitStatus::kInvalid);
}

TEST(EventInterruptManager, PriorityAboveCapIsRecordedButNotQueued) {
  EventInterruptManager manager(make_config());
  const auto signal = make_signal("ESTOP_NEEDED", 1.0, EventPriority::kCritical);

  EXPECT_EQ(manager.submit(signal, 1.0).status, SubmitStatus::kPriorityCapped);
  EXPECT_EQ(manager.pending_count(), 0u);
  EXPECT_FALSE(manager.tick(1.1));  // 没有候选，不允许抢占
  EXPECT_EQ(manager.state(), MissionState::kRunning);
}

TEST(EventInterruptManager, HysteresisNeedsConsecutiveFrames) {
  EventInterruptManager manager(make_config());
  const auto signal = make_signal("SLOT_OCCUPIED", 0.0);

  EXPECT_EQ(manager.submit(signal, 1.0).status, SubmitStatus::kQueued);
  EventSignal second = signal;
  second.stamp_s = 1.1;
  EXPECT_EQ(manager.submit(second, 1.1).status, SubmitStatus::kQueued);
  // 只有 2 帧，不够 3 帧：不许进待处理队列
  EXPECT_EQ(manager.pending_count(), 0u);
  EXPECT_FALSE(manager.tick(2.5));

  EventSignal third = signal;
  third.stamp_s = 1.2;
  EXPECT_EQ(manager.submit(third, 1.2).status, SubmitStatus::kConfirmed);
  EXPECT_EQ(manager.pending_count(), 1u);
}

TEST(EventInterruptManager, DuplicateWithinDedupeWindowIsIgnored) {
  EventInterruptManager manager(make_config());
  const auto signal = make_signal("SLOT_OCCUPIED", 0.0);

  EXPECT_EQ(manager.submit(signal, 1.0).status, SubmitStatus::kQueued);
  // 回声窗口（0.02 s）内同一 key 重复上报：算回声，不加帧
  EXPECT_EQ(manager.submit(signal, 1.005).status, SubmitStatus::kDuplicate);
  EXPECT_EQ(manager.submit(signal, 1.010).status, SubmitStatus::kDuplicate);
}

TEST(EventInterruptManager, StaleFramesDoNotAccumulateIntoConfirmation) {
  EventInterruptManager manager(make_config());
  const auto signal = make_signal("SLOT_OCCUPIED", 0.0);

  EXPECT_EQ(manager.submit(signal, 1.0).status, SubmitStatus::kQueued);
  EXPECT_EQ(manager.submit(signal, 1.1).status, SubmitStatus::kQueued);
  // 隔了很久才来的第三帧：前两帧已过期，计数归零，不许"凑"成确认
  EventSignal late = signal;
  late.stamp_s = 100.0;
  EXPECT_EQ(manager.submit(late, 100.0).status, SubmitStatus::kQueued);
  EXPECT_EQ(manager.pending_count(), 0u);
}

TEST(EventInterruptManager, FullStateMachineResumeKeepsLogicalStateOnly) {
  EventInterruptManager manager(make_config());

  LogicalState state;
  state.current_goal_id = "goal-build-3";
  state.target_tower_id = "tower_site_03";
  state.step_index = 2;
  state.fact_slots["transfer:A"] = "OCCUPIED";
  manager.set_logical_state(state);

  const auto signal = make_signal("TOWER_LEANING", 0.0, EventPriority::kHigh);
  ASSERT_EQ(feed(manager, signal, 3, 1.0), SubmitStatus::kConfirmed);

  ASSERT_TRUE(manager.tick(5.0));
  EXPECT_EQ(manager.state(), MissionState::kPreemptRequested);
  // 抢占瞬间冻结逻辑状态：后续外部改动不影响"被中断时的现场"
  EXPECT_EQ(manager.interrupted_state().current_goal_id, "goal-build-3");
  EXPECT_EQ(manager.interrupted_state().step_index, 2);

  LogicalState changed;
  changed.current_goal_id = "goal-build-4";
  manager.set_logical_state(changed);

  EXPECT_TRUE(manager.begin_cancelling(5.1));
  EXPECT_EQ(manager.state(), MissionState::kCancelling);
  EXPECT_TRUE(manager.finish_cancelling(5.4));
  EXPECT_EQ(manager.state(), MissionState::kInterrupted);
  EXPECT_EQ(manager.interrupted_state().current_goal_id, "goal-build-3");

  EXPECT_TRUE(manager.begin_resuming(5.5));
  EXPECT_EQ(manager.state(), MissionState::kResuming);
  EXPECT_TRUE(manager.finish_resuming(6.0));
  EXPECT_EQ(manager.state(), MissionState::kRunning);
  EXPECT_FALSE(manager.active_event().has_value());
}

TEST(EventInterruptManager, StateMachineTransitionsAreStrict) {
  EventInterruptManager manager(make_config());
  // 没有抢占请求时不许跳步
  EXPECT_FALSE(manager.begin_cancelling(1.0));
  EXPECT_FALSE(manager.finish_cancelling(1.0));
  EXPECT_FALSE(manager.begin_resuming(1.0));
  EXPECT_FALSE(manager.finish_resuming(1.0));
  EXPECT_EQ(manager.state(), MissionState::kRunning);
}

TEST(EventInterruptManager, CooldownBlocksImmediateRefire) {
  EventInterruptManager manager(make_config());
  const auto signal = make_signal("TOWER_LEANING", 0.0, EventPriority::kHigh);
  ASSERT_EQ(feed(manager, signal, 3, 1.0), SubmitStatus::kConfirmed);

  ASSERT_TRUE(manager.tick(5.0));
  ASSERT_TRUE(manager.begin_cancelling(5.1));
  ASSERT_TRUE(manager.finish_cancelling(5.2));
  ASSERT_TRUE(manager.begin_resuming(5.3));
  ASSERT_TRUE(manager.finish_resuming(5.4));

  // 修复后立刻又抖一次：冷却期内不许再抢占
  EventSignal refire = signal;
  refire.stamp_s = 6.0;
  EXPECT_EQ(manager.submit(refire, 6.0).status, SubmitStatus::kCoolingDown);

  // 冷却过后（>5 s）才允许重新计数
  EXPECT_EQ(manager.submit(refire, 12.0).status, SubmitStatus::kQueued);
}

TEST(EventInterruptManager, PendingQueueKeepsHigherPriorityWhenFull) {
  SchedulerConfig config = make_config();
  config.max_pending = 1;
  EventInterruptManager manager(config);

  const auto low = make_signal("LOW_EVENT", 0.0, EventPriority::kNormal);
  ASSERT_EQ(feed(manager, low, 3, 1.0), SubmitStatus::kConfirmed);
  ASSERT_EQ(manager.pending_count(), 1u);

  // 更高优先级事件到达：把低优先级的挤出去
  const auto high = make_signal("TOWER_LEANING", 0.0, EventPriority::kHigh);
  ASSERT_EQ(feed(manager, high, 3, 10.0), SubmitStatus::kConfirmed);
  const auto drained = manager.drain_pending(1);
  ASSERT_EQ(drained.size(), 1u);
  EXPECT_EQ(drained.front().code, "TOWER_LEANING");
}

TEST(EventInterruptManager, TickDoesNothingWhileNotRunning) {
  EventInterruptManager manager(make_config());
  const auto signal = make_signal("TOWER_LEANING", 0.0, EventPriority::kHigh);
  ASSERT_EQ(feed(manager, signal, 3, 1.0), SubmitStatus::kConfirmed);
  ASSERT_TRUE(manager.tick(5.0));  // 已进入 PREEMPT_REQUESTED

  // 抢占未完成期间，再来事件也不许叠加抢占
  const auto second = make_signal("TOP_FACE_MISMATCH", 0.0, EventPriority::kHigh);
  feed(manager, second, 3, 5.2);
  EXPECT_FALSE(manager.tick(6.0));
  EXPECT_EQ(manager.state(), MissionState::kPreemptRequested);
}
