// 节点侧输入实况统计的测试。
//
// 这一层的价值是**把"相机有画面、视觉没结果"变成可判读的数字**，所以用例都针对
// 那三种在相机侧看起来一样的故障：
// * 相机正常 + 节点收得少   -> rgb_hz 明显小于相机频率（DDS/QoS 问题）；
// * 收到帧但龄期大          -> rgb_age_s 大（处理慢/传输慢）；
// * 收到但配不上对          -> sync_fail 涨、sync_delta_ms 超门限。
#include <gtest/gtest.h>

#include <cmath>

#include "nvwa_br_perception_core/input_rate.hpp"
#include "nvwa_br_perception_core/rgbd_pairing_queue.hpp"

namespace
{
using nvwa::perception::InputRateMonitor;
using nvwa::perception::InputRateSnapshot;
using nvwa::perception::RateWindow;
}  // namespace

TEST(RateWindow, CountsEventsInsideTheWindow)
{
  RateWindow window(1.0);
  for (int index = 0; index < 30; ++index) {
    window.tick(100.0 + static_cast<double>(index) * (1.0 / 30.0));
  }
  // 30 个事件落在 1 s 窗口里 -> 30 Hz。
  EXPECT_NEAR(window.hz(100.0 + 29.0 / 30.0), 30.0, 1.0);
  // 采集跨度 0.967 s 还没填满 1 s 窗口；再过一帧才算填满。
  EXPECT_FALSE(window.filled(100.0 + 29.0 / 30.0));
  EXPECT_TRUE(window.filled(101.05));
}

TEST(RateWindow, OldEventsExpireSoAStallShowsUpAsZero)
{
  RateWindow window(1.0);
  for (int index = 0; index < 30; ++index) {
    window.tick(100.0 + static_cast<double>(index) * (1.0 / 30.0));
  }
  // 相机停了 5 s：窗口内已没有事件，频率必须掉到 0，而不是保留历史平均值。
  EXPECT_DOUBLE_EQ(window.hz(105.0), 0.0);
  EXPECT_EQ(window.count(105.0), 0U);
}

TEST(RateWindow, PartialWindowIsALowerBoundNotAnExtrapolation)
{
  RateWindow window(1.0);
  window.tick(100.0);
  window.tick(100.1);
  // 窗口尚未填满：给下界 2 Hz，而不外推成 20 Hz。
  EXPECT_NEAR(window.hz(100.1), 2.0, 1e-9);
  EXPECT_FALSE(window.filled(100.1));
}

TEST(InputRateMonitor, ReportsReceiveRateApartFromCameraRate)
{
  // 场景：相机按 30 Hz 推出（采集时刻 30 Hz 均匀），但节点每秒只收到 1 帧。
  // 这正是"相机有画面、视觉没结果"的形态 —— 必须能从 rgb_hz 一眼看出来。
  InputRateMonitor monitor(1.0);
  for (int index = 0; index < 200; ++index) {
    const double stamp = 100.0 + static_cast<double>(index) * (1.0 / 30.0);
    if (index % 30 == 0) {  // 只有每 30 帧到达一次
      monitor.on_rgb(stamp, stamp);
    }
  }
  const double now = 100.0 + 199.0 / 30.0;
  const InputRateSnapshot snapshot = monitor.snapshot(now);
  EXPECT_LE(snapshot.rgb_hz, 2.0) << "节点侧收到频率必须反映真实到达量，不能反映相机出图量";
  // 而且最近一帧还不算太旧 —— 说明"能收到、但收得很少"，不是"彻底收不到"。
  EXPECT_GE(snapshot.rgb_age_s, 0.0);
  EXPECT_LT(snapshot.rgb_age_s, 1.1);
}

TEST(InputRateMonitor, AgesAndSyncDeltaComeFromCaptureStamps)
{
  InputRateMonitor monitor(1.0);
  const double now = 100.0;
  monitor.on_rgb(now - 0.050, now);   // 彩色帧晚到 50 ms
  monitor.on_depth(now - 0.060, now);  // 深度帧晚到 60 ms
  monitor.on_frame_synced(now - 0.050, now - 0.060, now);

  const InputRateSnapshot snapshot = monitor.snapshot(now);
  EXPECT_NEAR(snapshot.rgb_age_s, 0.050, 1e-9);
  EXPECT_NEAR(snapshot.depth_age_s, 0.060, 1e-9);
  // 同步差取绝对值：10 ms，落在 60 ms 门限内。
  EXPECT_NEAR(snapshot.sync_delta_ms, 10.0, 1e-6);
  EXPECT_EQ(snapshot.sync_ok, 1U);
  EXPECT_EQ(snapshot.sync_fail, 0U);
  EXPECT_NEAR(snapshot.sync_age_s, 0.0, 1e-9);
}

TEST(InputRateMonitor, SyncDeltaGoesStaleInsteadOfShowingAnOldSuccess)
{
  // 曾经配上过，之后一直配不上：sync_delta_ms 不能还挂着那个旧的成功值，
  // 否则运维看到"同步=2.1ms"会以为链路正常。过期就该消失。
  InputRateMonitor monitor(1.0);
  monitor.on_frame_synced(100.0, 100.002, 100.0);
  ASSERT_NEAR(monitor.snapshot(100.0).sync_delta_ms, 2.0, 1e-6);

  // 之后连续 3 帧都配不上（同一个窗口内）。
  for (int index = 0; index < 3; ++index) {
    monitor.on_frame_unsynced(100.2 + static_cast<double>(index) * 0.2);
  }
  const InputRateSnapshot snapshot = monitor.snapshot(100.6);
  EXPECT_DOUBLE_EQ(snapshot.sync_delta_ms, -1.0) << "最近一次没配上时，旧的成功值必须撤销";
  EXPECT_EQ(snapshot.sync_fail, 3U);
}

TEST(InputRateMonitor, FrameLevelPairingIsCountedOncePerFrame)
{
  // 帧级口径：同一帧无论有几个候选都只记一次。这条用例把口径钉住，
  // 防止有人把候选级统计搬回来（那会把成功率变成候选数加权值）。
  InputRateMonitor monitor(1.0);
  for (int index = 0; index < 10; ++index) {
    monitor.on_frame_unsynced(100.0 + static_cast<double>(index) * 0.05);
  }
  const InputRateSnapshot snapshot = monitor.snapshot(100.5);
  EXPECT_EQ(snapshot.sync_ok, 0U);
  EXPECT_EQ(snapshot.sync_fail, 10U);
}

TEST(InputRateMonitor, MissingFramesReportSentinelNotZeroAge)
{
  // 还没收到过任何帧时，龄期必须是 -1（未知），不能报 0 让人误以为"刚刚收到"。
  InputRateMonitor monitor(1.0);
  monitor.on_frame_unsynced(100.0);
  const InputRateSnapshot snapshot = monitor.snapshot(100.0);
  EXPECT_DOUBLE_EQ(snapshot.rgb_age_s, -1.0);
  EXPECT_DOUBLE_EQ(snapshot.depth_age_s, -1.0);
  EXPECT_DOUBLE_EQ(snapshot.sync_delta_ms, -1.0);
  EXPECT_EQ(snapshot.sync_fail, 1U);
}

// ---------------------------------------------------------------------------
// judge_sync_pair：按 stamp 双向配对，与到达顺序无关（修复"深度晚到被误判失配"）。
// ---------------------------------------------------------------------------
using nvwa::perception::judge_sync_pair;
using nvwa::perception::SyncVerdict;

TEST(SyncPairing, DepthArrivingLateIsPendingThenSynced)
{
  // RGB stamp=100.000 到达时，已到达的深度只有 99.933（67ms 前）：
  // 深度流还没覆盖到 100.060 -> PENDING（不是失配）。
  const auto pending = judge_sync_pair(100.000, {99.933}, 0.060);
  EXPECT_EQ(pending.verdict, SyncVerdict::PENDING);
  // 深度 100.000 到达后 -> 配对成功（消除了"深度晚于 RGB"造成的误判）。
  const auto synced = judge_sync_pair(100.000, {99.933, 100.000}, 0.060);
  EXPECT_EQ(synced.verdict, SyncVerdict::SYNCED);
  EXPECT_NEAR(synced.depth_stamp_s, 100.000, 1e-9);
}

TEST(SyncPairing, DepthAheadSyncsImmediately)
{
  // 深度先到（100.001）-> RGB 一到就配上，无需等待。
  const auto synced = judge_sync_pair(100.000, {99.933, 100.001}, 0.060);
  EXPECT_EQ(synced.verdict, SyncVerdict::SYNCED);
  EXPECT_NEAR(synced.depth_stamp_s, 100.001, 1e-9);
}

TEST(SyncPairing, GenuineDesyncBecomesUnsynced)
{
  // 深度流已经越过 rgb+tolerance（100.070 > 100.060）-> 确定失配，不再等。
  const auto unsynced = judge_sync_pair(100.000, {99.933, 100.070}, 0.060);
  EXPECT_EQ(unsynced.verdict, SyncVerdict::UNSYNCED);
}

TEST(SyncPairing, EmptyDepthHistoryStaysPending)
{
  const auto pending = judge_sync_pair(100.000, {}, 0.060);
  EXPECT_EQ(pending.verdict, SyncVerdict::PENDING);
}


// W1-R7.2: no pending RGB frame may vanish without an explicit terminal event.
TEST(RgbdQueue, TwoRgbBeforeTwoDepthNoOverwrite)
{
  nvwa::perception::RgbdPairingQueue q;
  EXPECT_TRUE(q.push_rgb(100.000, 1.000).empty());
  EXPECT_TRUE(q.push_rgb(100.0667, 1.001).empty());
  EXPECT_EQ(q.counters().pending, 2U);
  const auto events = q.reconcile({100.0667, 100.000}, 1.02);
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(q.counters().ok_total, 2U);
  EXPECT_EQ(q.counters().pending, 0U);
}

TEST(RgbdQueue, OneDepthCannotServeTwoRgb)
{
  nvwa::perception::RgbdPairingQueue q;
  q.push_rgb(100.000, 1.0);
  q.push_rgb(100.040, 1.01);
  const auto events = q.reconcile({100.039}, 1.02);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_NEAR(events.front().rgb_stamp_s, 100.040, 1e-9);
  EXPECT_EQ(q.counters().pending, 1U);
}

TEST(RgbdQueue, MissingDepthEventuallyTimesOut)
{
  nvwa::perception::RgbdPairingQueue q;
  q.push_rgb(100.0, 1.0);
  EXPECT_TRUE(q.reconcile({}, 1.2).empty());
  const auto events = q.reconcile({}, 1.9);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events.front().result, nvwa::perception::PairResult::TIMEOUT);
  EXPECT_EQ(q.counters().timeout_total, 1U);
}

TEST(RgbdQueue, OverflowIsExplicitlyAccounted)
{
  nvwa::perception::RgbdPairingQueue q(2);
  q.push_rgb(100.0, 1.0);
  q.push_rgb(100.1, 1.1);
  const auto events = q.push_rgb(100.2, 1.2);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events.front().result, nvwa::perception::PairResult::QUEUE_OVERFLOW);
  const auto c = q.counters();
  EXPECT_EQ(c.rgb_total, c.ok_total + c.fail_total + c.pending);
  EXPECT_EQ(c.overflow_total, 1U);
}

TEST(RgbdQueue, InvalidStampIsNotSilentlyDropped)
{
  nvwa::perception::RgbdPairingQueue q;
  const auto events = q.push_rgb(0.0, 1.0);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events.front().result, nvwa::perception::PairResult::INVALID_STAMP);
  const auto c = q.counters();
  EXPECT_EQ(c.rgb_total, 1U);
  EXPECT_EQ(c.fail_total, 1U);
  EXPECT_EQ(c.pending, 0U);
}
