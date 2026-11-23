// 黑板：摄入、排序、门控、流健康、扫描独占、计数器。
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/blackboard.hpp"

namespace nmr = nvwa::mission;

namespace
{
constexpr double kNow = 100.0;

nmr::FactStamp stamp_at(double observed, double received = -1.0)
{
  nmr::FactStamp s;
  s.observed_at_s = observed;
  s.received_s = received < 0.0 ? observed : received;
  return s;
}

nmr::SlotFact slot(const std::string & id, const std::string & state, double observed = kNow,
                   float confidence = 0.9F)
{
  nmr::SlotFact f;
  f.stamp = stamp_at(observed);
  f.frame_id = "base_link";
  f.group = "tower";
  f.slot_id = id;
  f.state = state;
  f.confidence = confidence;
  f.source_level = nmr::SourceLevel::L0_ROI_3D;
  f.ttl_s = 5.0;
  return f;
}

nmr::TowerFact tower(const std::string & id, const std::string & level, bool is_public,
                     int layers = 3, double observed = kNow)
{
  nmr::TowerFact f;
  f.stamp = stamp_at(observed);
  f.frame_id = "base_link";
  f.slot_id = id;
  f.level = level;
  f.is_public_build_zone = is_public;
  f.state_code = 4;
  f.state_name = "COMPLETE";
  f.layers.assign(static_cast<std::size_t>(layers), "BOX");
  f.confidence = 0.9F;
  f.source_level = nmr::SourceLevel::L0_ROI_3D;
  f.structurally_complete = layers == 3;
  f.alignment_verified = true;
  f.alignment_precise = true;
  f.top_face_code = 1;
  f.foundation_team_code = 1;
  f.middle_team_code = 1;
  return f;
}

nmr::AlignmentFact alignment(const std::string & slot, double observed = kNow)
{
  nmr::AlignmentFact f;
  f.stamp = stamp_at(observed);
  f.frame_id = "base_link";
  f.tower_slot = slot;
  f.valid = true;
  f.confidence = 0.9F;
  f.source_level = nmr::SourceLevel::L0_ROI_3D;
  f.dx_m = 0.001;
  f.dy_m = 0.001;
  f.edge_alignment_valid = true;
  f.center_uncertainty_m = 0.001;
  return f;
}
}  // namespace

// ---------------------------------------------------------------------------
// 摄入：基本
// ---------------------------------------------------------------------------
TEST(BlackboardIngestTest, FirstFactIsAccepted)
{
  nmr::Blackboard bb;
  const auto results = bb.ingest_world_state({slot("transfer_01", "EMPTY")}, stamp_at(kNow), kNow);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0], nmr::Ingest::ACCEPTED);
  ASSERT_NE(bb.slot("transfer_01"), nullptr);
  EXPECT_EQ(bb.slot("transfer_01")->state, "EMPTY");
}

TEST(BlackboardIngestTest, EmptyBatchDoesNotPretendAnything)
{
  nmr::Blackboard bb;
  const auto results = bb.ingest_world_state({}, stamp_at(kNow), kNow);
  EXPECT_TRUE(results.empty());
  // 空消息不会让黑板"看起来健康"：流状态里 seen 仍然为 false。
  EXPECT_FALSE(bb.world_state_stream().seen);
  EXPECT_TRUE(bb.world_state_stream().stale(kNow, 1.0));
}

// ---------------------------------------------------------------------------
// R1：旧观测不覆盖新观测
// ---------------------------------------------------------------------------
TEST(BlackboardOrderingTest, OlderFactIsRejected)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "PRESENT", 100.0)}, stamp_at(100.0), kNow);

  const auto results = bb.ingest_world_state({slot("s1", "EMPTY", 90.0)}, stamp_at(90.0), kNow);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0], nmr::Ingest::REJECTED_OLDER);
  // 乱序到达不覆盖。允许旧覆盖新会让世界状态在旧值/新值之间抖动，
  // 而抖动期间任何基于它的决策都是随机的。
  EXPECT_EQ(bb.slot("s1")->state, "PRESENT");
}

TEST(BlackboardOrderingTest, DuplicateTimestampIsRejectedAsDuplicate)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "PRESENT", 100.0)}, stamp_at(100.0), kNow);
  const auto results = bb.ingest_world_state({slot("s1", "EMPTY", 100.0)}, stamp_at(100.0), kNow);
  // 同一时刻重复投递：与"更旧"分开报告（现象不同，排查方向也不同）。
  EXPECT_EQ(results[0], nmr::Ingest::REJECTED_DUPLICATE);
  EXPECT_EQ(bb.slot("s1")->state, "PRESENT");
}

TEST(BlackboardOrderingTest, NewerFactWins)
{
  nmr::Blackboard bb;
  // P0-3：两个事实都必须落在 kNow 之前。"更新"是相对关系，旧版本用 101.0
  // （比 kNow 晚 1 s）来构造"更新"，只是靠 clamp_age 的乐观夹 0 才通过；
  // 未来时刻现在按时钟错乱处理并被拒绝，所以改用 99.0 -> 100.0。
  bb.ingest_world_state({slot("s1", "EMPTY", 99.0)}, stamp_at(99.0), kNow);
  const auto results = bb.ingest_world_state({slot("s1", "PRESENT", 100.0)}, stamp_at(100.0), kNow);
  EXPECT_EQ(results[0], nmr::Ingest::ACCEPTED);
  EXPECT_EQ(bb.slot("s1")->state, "PRESENT");
}

TEST(BlackboardOrderingTest, RejectionsAreCountedPerStream)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "PRESENT", 100.0)}, stamp_at(100.0), kNow);
  bb.ingest_world_state({slot("s1", "EMPTY", 90.0)}, stamp_at(90.0), kNow);
  EXPECT_EQ(bb.world_state_stream().total, 2u);
  EXPECT_EQ(bb.world_state_stream().rejected, 1u);
  EXPECT_EQ(bb.world_state_stream().last_reject, nmr::Ingest::REJECTED_OLDER);
}

// ---------------------------------------------------------------------------
// 过期：UNKNOWN 而非 FALSE
// ---------------------------------------------------------------------------
TEST(BlackboardUnknownTest, ExpiredSlotTruthIsUnknown)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "EMPTY", 10.0)}, stamp_at(10.0), 10.0);
  ASSERT_EQ(bb.slot_truth("s1", {"COMPLETE"}, 10.0), nmr::Truth::FALSE);

  // 90 秒之后：事实过期。
  // 关键断言：变成 UNKNOWN，而不是 FALSE。"过期 = 我不知道"，
  // 而不是"我看清它不合格"。后者会让任务层去纠错一个可能正常的现场。
  EXPECT_EQ(bb.slot_truth("s1", {"COMPLETE"}, kNow), nmr::Truth::UNKNOWN);
}

TEST(BlackboardUnknownTest, MissingSlotIsUnknown)
{
  nmr::Blackboard bb;
  // 从未收到。UNKNOWN，不是 FALSE。
  // 当 FALSE 会让行为树去"纠正"一个可能根本不存在的状态。
  EXPECT_EQ(bb.slot_truth("never_seen", {"COMPLETE"}, kNow), nmr::Truth::UNKNOWN);
}

TEST(BlackboardUnknownTest, VisionUnknownStaysUnknown)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "UNKNOWN")}, stamp_at(kNow), kNow);
  EXPECT_EQ(bb.slot_truth("s1", {"COMPLETE"}, kNow), nmr::Truth::UNKNOWN);
}

TEST(BlackboardUnknownTest, UnusableFactIsStillStoredForDebugging)
{
  nmr::Blackboard bb;
  // 置信度过低：仍然写入（调试要看得到最后一条是什么），但查询是 UNKNOWN。
  const auto results = bb.ingest_world_state({slot("s1", "COMPLETE", kNow, 0.1F)},
                                             stamp_at(kNow), kNow);
  EXPECT_EQ(results[0], nmr::Ingest::ACCEPTED_BUT_UNUSABLE);
  ASSERT_NE(bb.slot("s1"), nullptr);
  EXPECT_EQ(bb.slot("s1")->state, "COMPLETE");
  EXPECT_EQ(bb.slot_truth("s1", {"COMPLETE"}, kNow), nmr::Truth::UNKNOWN);
}

// ---------------------------------------------------------------------------
// header.stamp 为 0
// ---------------------------------------------------------------------------
TEST(BlackboardStampZeroTest, ZeroObservedFallsBackToBatchAndIsMarked)
{
  nmr::Blackboard bb;
  auto f = slot("s1", "EMPTY");
  f.stamp.observed_at_s = 0.0;  // 消息没填
  f.stamp.received_s = 0.0;

  bb.ingest_world_state({f}, stamp_at(kNow), kNow);

  const auto * stored = bb.slot("s1");
  ASSERT_NE(stored, nullptr);
  // 兜底成批次 stamp，并且**必须标记为推导值**。
  // 不标的话，一个不填观测时刻的发布者看起来与正常发布者完全一样，
  // 而它的"龄期"其实只是一个上界。
  EXPECT_DOUBLE_EQ(stored->stamp.observed_at_s, kNow);
  EXPECT_TRUE(stored->stamp.observed_is_derived);
}

TEST(BlackboardStampZeroTest, BothStampsZeroMeansNeverObserved)
{
  nmr::Blackboard bb;
  auto f = slot("s1", "EMPTY");
  f.stamp.observed_at_s = 0.0;
  f.stamp.received_s = 0.0;

  // 批次 stamp 也是 0（整条消息都没填时间）。
  bb.ingest_world_state({f}, stamp_at(0.0), kNow);

  // 此时"这条事实是什么时候观测的"完全不可知。
  // 结果是 UNKNOWN —— 不能假装它是刚刚观测的。
  EXPECT_EQ(bb.slot_truth("s1", {"EMPTY"}, kNow), nmr::Truth::UNKNOWN);
}

// ---------------------------------------------------------------------------
// 塔事实与 tower_site 门控
// ---------------------------------------------------------------------------
TEST(BlackboardTowerTest, FreshTowerGivesSite)
{
  nmr::Blackboard bb;
  bb.ingest_towers({tower("l1_public_1", "L1", true)}, stamp_at(kNow), kNow);
  const auto site = bb.tower_site("l1_public_1", kNow);
  ASSERT_TRUE(site.has_value());
  EXPECT_EQ(site->zone, nmr::Zone::L1_PUBLIC);
  EXPECT_EQ(site->layers, 3);
  EXPECT_TRUE(site->alignment_precise);
}

TEST(BlackboardTowerTest, ExpiredTowerGivesNoSite)
{
  nmr::Blackboard bb;
  // 注意必须显式给 observed：helper 的默认参数是 kNow，
  // 只写三个实参的话塔自身时刻仍是"现在"，于是它并不过期（测试会假失败）。
  bb.ingest_towers({tower("l1_public_1", "L1", true, 3, 10.0)}, stamp_at(10.0), 10.0);
  // 拿 90 秒前的塔状态去放层是危险的（塔可能已被推倒）。
  // tower_site() 是唯一给守卫供塔事实的入口，它必须做这道门控。
  EXPECT_FALSE(bb.tower_site("l1_public_1", kNow).has_value());
  EXPECT_EQ(bb.tower_freshness("l1_public_1", kNow), nmr::Truth::UNKNOWN);
}

TEST(BlackboardTowerTest, UnknownTowerGivesNoSite)
{
  nmr::Blackboard bb;
  EXPECT_FALSE(bb.tower_site("nope", kNow).has_value());
}

TEST(BlackboardTowerTest, AlignmentTruthUsesSigma)
{
  nmr::Blackboard bb;
  bb.ingest_alignment(alignment("l1_public_1"), kNow);
  EXPECT_EQ(bb.alignment_truth("l1_public_1", kNow, 0.010), nmr::Truth::TRUE);

  auto borderline = alignment("l1_private_1");
  borderline.dx_m = 0.0099;
  borderline.center_uncertainty_m = 0.006;
  bb.ingest_alignment(borderline, kNow);
  EXPECT_EQ(bb.alignment_truth("l1_private_1", kNow, 0.010), nmr::Truth::UNKNOWN);
}

// ---------------------------------------------------------------------------
// 保护法则输入
// ---------------------------------------------------------------------------
TEST(BlackboardProtectionTest, OnlyUsableTowersAreIncluded)
{
  nmr::Blackboard bb;
  bb.ingest_towers({tower("l1_private_1", "L1", false, 3, kNow),
                    tower("l1_public_1", "L1", true, 3, 10.0)},
                   stamp_at(kNow), kNow);

  const auto input = bb.protection_inputs(kNow);
  // private 那座新鲜 -> 包含；public 那座 90 秒前 -> 排除。
  EXPECT_EQ(input.sites.size(), 1u);
  EXPECT_EQ(input.sites[0].slot_id, "l1_private_1");
  ASSERT_EQ(input.excluded.size(), 1u);
  EXPECT_EQ(input.excluded[0].first, "l1_public_1");
  // 排除原因要能区分"不可用"与"不合格"：前者重测，后者重搭塔。
  EXPECT_EQ(input.excluded[0].second, "AGE_EXCEEDED");
}

TEST(BlackboardProtectionTest, SitesAndTeamsStayAligned)
{
  nmr::Blackboard bb;
  bb.ingest_towers({tower("a", "L1", false), tower("b", "L1", true)}, stamp_at(kNow), kNow);
  const auto input = bb.protection_inputs(kNow);
  // sites 与 teams 必须一一对应，否则 ProtectionLatch 会直接拒判。
  EXPECT_EQ(input.sites.size(), input.teams.size());
  for (const auto & teams : input.teams) {
    EXPECT_EQ(teams.foundation, nmr::Team::RED);
    EXPECT_EQ(teams.middle, nmr::Team::RED);
  }
}

TEST(BlackboardProtectionTest, UnknownColorCodesStayNullopt)
{
  nmr::Blackboard bb;
  auto t = tower("a", "L1", false);
  t.foundation_team_code = 0;  // UNKNOWN
  t.middle_team_code = 9;      // 未知编码
  bb.ingest_towers({t}, stamp_at(kNow), kNow);

  const auto input = bb.protection_inputs(kNow);
  ASSERT_EQ(input.teams.size(), 1u);
  // 未知颜色不能猜成任何队：颜色判错就是送分给对方。
  EXPECT_FALSE(input.teams[0].foundation.has_value());
  EXPECT_FALSE(input.teams[0].middle.has_value());
}

// ---------------------------------------------------------------------------
// 流健康
// ---------------------------------------------------------------------------
TEST(BlackboardStreamTest, NeverSeenStreamIsStale)
{
  nmr::Blackboard bb;
  // 最危险的情况：相机没开，而所有检查都"通过"。
  // 从未收到必须判断流，不能判健康。
  EXPECT_TRUE(bb.world_state_stream().stale(kNow, 1.0));
  EXPECT_TRUE(bb.tower_stream().stale(kNow, 1.0));
  EXPECT_TRUE(bb.alignment_stream().stale(kNow, 1.0));
  EXPECT_FALSE(bb.facts_healthy(kNow));
  EXPECT_TRUE(std::isinf(bb.world_state_stream().gap_s(kNow)));
}

TEST(BlackboardStreamTest, StreamGoesStaleAfterGap)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "EMPTY")}, stamp_at(kNow), kNow);
  bb.ingest_towers({tower("l1_public_1", "L1", true)}, stamp_at(kNow), kNow);
  bb.ingest_alignment(alignment("l1_public_1"), kNow);

  EXPECT_TRUE(bb.facts_healthy(kNow));
  // 1.5 秒没有新消息 -> 断流（默认 max_stream_gap_s = 1.0）。
  EXPECT_FALSE(bb.facts_healthy(kNow + 1.5));
}

TEST(BlackboardStreamTest, StreamGapIsIndependentOfFactTtl)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "EMPTY")}, stamp_at(kNow), kNow);
  EXPECT_TRUE(bb.world_state_stream().seen);
  EXPECT_DOUBLE_EQ(bb.world_state_stream().gap_s(kNow + 0.25), 0.25);
}

// ---------------------------------------------------------------------------
// 扫描独占
// ---------------------------------------------------------------------------
TEST(ScanTokenTest, SecondAcquireIsRejectedWhileBusy)
{
  nmr::ScanToken token;
  EXPECT_TRUE(token.acquire("SLOT", "l1_public_1", kNow, 2.0));
  // 视觉节点只有单个请求槽位（后一个会静默覆盖前一个）。
  // 任务层必须拒绝而不是覆盖，否则现象是"我请求了但事实没更新"。
  EXPECT_FALSE(token.acquire("SLOT", "l1_private_1", kNow, 2.0));
  EXPECT_EQ(token.zone(), "l1_public_1");
}

TEST(ScanTokenTest, ExpiredRequestCanBeReplaced)
{
  nmr::ScanToken token;
  ASSERT_TRUE(token.acquire("SLOT", "a", kNow, 1.0));
  EXPECT_FALSE(token.expired(kNow));
  EXPECT_TRUE(token.expired(kNow + 1.0));
  // 过期的在途请求不阻塞新请求。
  EXPECT_TRUE(token.acquire("SLOT", "b", kNow + 1.0, 1.0));
  EXPECT_EQ(token.zone(), "b");
}

TEST(ScanTokenTest, ReleaseFreesTheSlot)
{
  nmr::ScanToken token;
  ASSERT_TRUE(token.acquire("SLOT", "a", kNow, 2.0));
  token.release();
  EXPECT_FALSE(token.busy());
  EXPECT_TRUE(token.acquire("SLOT", "b", kNow, 2.0));
}

// ---------------------------------------------------------------------------
// 计数器：UNKNOWN 与 FALSE 必须分开
// ---------------------------------------------------------------------------
TEST(BlackboardCounterTest, UnknownAndFalseCountedSeparately)
{
  nmr::Blackboard bb;
  bb.count(nmr::Truth::UNKNOWN);
  bb.count(nmr::Truth::UNKNOWN);
  bb.count(nmr::Truth::FALSE);
  bb.count(nmr::Truth::TRUE);

  // 合并统计就分不清"看不清"和"看清了不合格"的比例，
  // 而这个比例决定下一步该改相机还是改策略。
  EXPECT_EQ(bb.counters().unknown, 2u);
  EXPECT_EQ(bb.counters().false_count, 1u);
  EXPECT_EQ(bb.counters().true_count, 1u);
}

// ---------------------------------------------------------------------------
// 急停、时钟跳变、摘要、清空
// ---------------------------------------------------------------------------
TEST(BlackboardMiscTest, EstopFlagIsTracked)
{
  nmr::Blackboard bb;
  EXPECT_FALSE(bb.estop());
  bb.set_estop(true);
  EXPECT_TRUE(bb.estop());
}

TEST(BlackboardCounterTest, TruthQueriesAreCountedAutomatically)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "COMPLETE")}, stamp_at(kNow), kNow);

  // 摘要一开始必须显示 queries=0，而不是 U=0 T=0 F=0。
  // 后者与"一切都正常"无法区分，属于"把不可观测补成看起来正常的数值"。
  EXPECT_NE(bb.summary(kNow).find("queries=0"), std::string::npos);

  EXPECT_EQ(bb.slot_truth("s1", {"COMPLETE"}, kNow), nmr::Truth::TRUE);
  // 查询本身累加计数：这样摘要里的 UNKNOWN 比例一定反映真实提问，
  // 而不是依赖调用方记得手动 count()。
  EXPECT_EQ(bb.counters().true_count, 1u);

  EXPECT_EQ(bb.slot_truth("s1", {"EMPTY"}, kNow), nmr::Truth::FALSE);
  EXPECT_EQ(bb.counters().false_count, 1u);

  // 未收到过的槽位也算一次 UNKNOWN 提问。
  EXPECT_EQ(bb.slot_truth("ghost", {"EMPTY"}, kNow), nmr::Truth::UNKNOWN);
  EXPECT_EQ(bb.counters().unknown, 1u);

  EXPECT_NE(bb.summary(kNow).find("U=1 T=1 F=1"), std::string::npos);
}

TEST(BlackboardMiscTest, SummaryMentionsStaleStreamsAndJumps)
{
  nmr::Blackboard bb;
  const auto empty = bb.summary(kNow);
  // 一条事实都没有时，三条流都该显示 STALE。
  EXPECT_NE(empty.find("ws=STALE"), std::string::npos);
  EXPECT_NE(empty.find("tw=STALE"), std::string::npos);
  EXPECT_NE(empty.find("al=STALE"), std::string::npos);

  bb.note_clock_jump(3);
  EXPECT_NE(bb.summary(kNow).find("clock_jumps=3"), std::string::npos);

  bb.set_estop(true);
  EXPECT_NE(bb.summary(kNow).find("ESTOP"), std::string::npos);
}

TEST(BlackboardMiscTest, ClearRemovesFactsButKeepsClockJumps)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("s1", "EMPTY")}, stamp_at(kNow), kNow);
  bb.note_clock_jump(2);
  bb.set_estop(true);

  bb.clear();
  EXPECT_EQ(bb.slot("s1"), nullptr);
  EXPECT_TRUE(bb.slot_ids().empty());
  EXPECT_FALSE(bb.estop());
  EXPECT_FALSE(bb.world_state_stream().seen);
  // clock_jumps 不清：它记录的是**时钟**的行为，与"这次会话收到了什么"无关。
  EXPECT_EQ(bb.clock_jumps(), 2u);
}

TEST(BlackboardMiscTest, IdsAreSortedForStableOutput)
{
  nmr::Blackboard bb;
  bb.ingest_world_state({slot("zeta", "EMPTY"), slot("alpha", "EMPTY")}, stamp_at(kNow), kNow);
  const auto ids = bb.slot_ids();
  ASSERT_EQ(ids.size(), 2u);
  // 稳定顺序：调试输出与测试断言都需要。
  EXPECT_EQ(ids[0], "alpha");
  EXPECT_EQ(ids[1], "zeta");
}
