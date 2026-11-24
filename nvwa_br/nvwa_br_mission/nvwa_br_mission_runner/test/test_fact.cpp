// 视觉事实的门控：时间戳、TTL、置信度、坐标系、三值。
//
// 这一组覆盖的是 P2 要求的四条硬规则：过期即 UNKNOWN、UNKNOWN≠FALSE、
// 旧观测不覆盖新观测、header.stamp 为 0 的显式处理。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/fact.hpp"

namespace nmr = nvwa::mission;

namespace
{
constexpr double kNow = 100.0;

nmr::FactStamp stamp_at(double observed)
{
  nmr::FactStamp s;
  s.observed_at_s = observed;
  s.received_s = observed;
  return s;
}

nmr::SlotFact fresh_slot(const std::string & state, double observed = kNow)
{
  nmr::SlotFact f;
  f.stamp = stamp_at(observed);
  f.frame_id = "base_link";
  f.group = "tower";
  f.slot_id = "l1_public_1";
  f.state = state;
  f.confidence = 0.9F;
  f.source_level = nmr::SourceLevel::L0_ROI_3D;
  f.ttl_s = 5.0;
  return f;
}

nmr::TowerFact fresh_tower()
{
  nmr::TowerFact f;
  f.stamp = stamp_at(kNow);
  f.frame_id = "base_link";
  f.slot_id = "l1_public_1";
  f.level = "L1";
  f.is_public_build_zone = true;
  f.state_code = 4;
  f.state_name = "COMPLETE";
  f.layers = {"BOX", "BOX", "TOP"};
  f.confidence = 0.9F;
  f.source_level = nmr::SourceLevel::L0_ROI_3D;
  f.structurally_complete = true;
  f.alignment_verified = true;
  f.alignment_precise = true;
  f.top_face_code = 1;
  return f;
}

nmr::AlignmentFact fresh_alignment(double dx = 0.001, double dy = 0.001, double sigma = 0.001)
{
  nmr::AlignmentFact f;
  f.stamp = stamp_at(kNow);
  f.frame_id = "base_link";
  f.tower_slot = "l1_public_1";
  f.valid = true;
  f.confidence = 0.9F;
  f.source_level = nmr::SourceLevel::L0_ROI_3D;
  f.dx_m = dx;
  f.dy_m = dy;
  f.edge_alignment_valid = true;
  f.center_uncertainty_m = sigma;
  return f;
}
}  // namespace

// ---------------------------------------------------------------------------
// 三值映射
// ---------------------------------------------------------------------------
TEST(FactTruthTest, VisionTruthMapsOneToOne)
{
  using V = nmr::VisionTruth;
  EXPECT_EQ(nmr::to_truth(V::TRUE), nmr::Truth::TRUE);
  EXPECT_EQ(nmr::to_truth(V::FALSE), nmr::Truth::FALSE);
  EXPECT_EQ(nmr::to_truth(V::UNKNOWN), nmr::Truth::UNKNOWN);
}

// ---------------------------------------------------------------------------
// 时间戳
// ---------------------------------------------------------------------------
TEST(FactStampTest, AgeIsNowMinusObserved)
{
  const auto s = stamp_at(90.0);
  EXPECT_DOUBLE_EQ(s.age_s(100.0), 10.0);
}

TEST(FactStampTest, NegativeAgeIsClampedOnlyWithinSkewTolerance)
{
  // 容差以内的负龄期是正常的时钟抖动/传输延迟 -> 夹 0，不判过期。
  const auto jitter = stamp_at(100.0 + 0.2);  // 比 now 晚 0.2 s
  EXPECT_DOUBLE_EQ(jitter.age_s(100.0), 0.0);
  EXPECT_FALSE(jitter.clock_skew_ahead(100.0));

  // 超出差容差（P0-3）：观测来自"未来"，只可能是时钟跳变/跨时钟域/回放。
  // 旧实现把它夹成 0，等于宣布"刚刚观测"——最坏的一种乐观。现在必须判过期。
  const auto future = stamp_at(200.0);
  EXPECT_TRUE(std::isinf(future.age_s(100.0)));
  EXPECT_TRUE(future.clock_skew_ahead(100.0));
}

TEST(FactStampTest, NonFiniteInputGivesInfiniteAge)
{
  auto s = stamp_at(1.0);
  // NaN 龄期必须变成 +inf（必然过期），不能变成 0（等于"刚刚观测过"）。
  EXPECT_TRUE(std::isinf(s.age_s(std::nan(""))));
  s.observed_at_s = std::nan("");
  EXPECT_TRUE(std::isinf(s.age_s(kNow)));
}

TEST(FactStampTest, NewerIsStrictlyGreater)
{
  EXPECT_TRUE(nmr::stamp_is_newer(stamp_at(101.0), stamp_at(100.0)));
  EXPECT_FALSE(nmr::stamp_is_newer(stamp_at(99.0), stamp_at(100.0)));
  // 相等 = 同一帧重复投递，不算更新。
  EXPECT_FALSE(nmr::stamp_is_newer(stamp_at(100.0), stamp_at(100.0)));
}

TEST(FactStampTest, ComparisonIgnoresReceivedTime)
{
  // 两条 observed 相同但 received 不同：仍然是"同一条事实"，不更新。
  // 若按 received 比，"晚到的同一帧"会覆盖"早到的"，世界状态就会白抖一次。
  auto incoming = stamp_at(100.0);
  incoming.received_s = 200.0;
  auto existing = stamp_at(100.0);
  existing.received_s = 50.0;
  EXPECT_FALSE(nmr::stamp_is_newer(incoming, existing));
}

TEST(FactStampTest, NonFiniteStampsNeverWinComparison)
{
  auto incoming = stamp_at(std::nan(""));
  incoming.received_s = 200.0;
  const auto existing = stamp_at(100.0);
  // 无法判定谁新 -> 不更新。保留旧值至少是曾经真实观测过的。
  EXPECT_FALSE(nmr::stamp_is_newer(incoming, existing));
}

// ---------------------------------------------------------------------------
// TTL 与新鲜度
// ---------------------------------------------------------------------------
TEST(SlotFactTest, FreshSlotIsUsable)
{
  const auto f = fresh_slot("COMPLETE");
  EXPECT_TRUE(f.staleness_reason(kNow, {}).empty());
}

TEST(SlotFactTest, MessageTtlExpiryMakesItUnusable)
{
  // ttl_s = 5，龄期 6 秒。
  const auto f = fresh_slot("COMPLETE", kNow - 6.0);
  EXPECT_EQ(f.staleness_reason(kNow, {}), "TTL_EXPIRED");
}

TEST(SlotFactTest, TaskFuseCatchesWhatTtlAllows)
{
  // 这是 P2 的关键设计：消息自带 ttl_s 与任务层 max_age_s 是**两层**保护。
  // tower 组的 ttl 是 10 秒，但任务层只允许 0.5 秒。
  // 只靠 ttl_s 的话，可以拿 9.9 秒前的塔状态去放下一层 —— 那时塔可能已被推倒。
  const auto f = fresh_slot("COMPLETE", kNow - 9.9);
  ASSERT_EQ(f.ttl_s, 5.0);

  nmr::FactPolicy loose;
  loose.max_age_s = 20.0;
  // 放宽任务层保险丝之后，消息 TTL 仍然要把它拦住 —— 两层保护互相独立。
  // （这里一开始写成了 EXPECT_TRUE(...empty())，注释说"仍应拦住"却断言"可用"，
  //   是测试写错了；代码本身是对的，先查 TTL 再查保险丝。）
  EXPECT_EQ(f.staleness_reason(kNow, loose), "TTL_EXPIRED");

  auto slow = fresh_slot("COMPLETE", kNow - 3.0);
  slow.ttl_s = 20.0;  // 假设视觉侧把 ttl 配得很宽
  nmr::FactPolicy tight;
  tight.max_age_s = 0.5;
  // 保险丝独立生效。
  EXPECT_EQ(slow.staleness_reason(kNow, tight), "AGE_EXCEEDED");
}

TEST(SlotFactTest, LowConfidenceIsUnusable)
{
  auto f = fresh_slot("COMPLETE");
  f.confidence = 0.2F;
  nmr::FactPolicy policy;
  policy.min_confidence = 0.5F;
  EXPECT_EQ(f.staleness_reason(kNow, policy), "LOW_CONFIDENCE");
}

TEST(SlotFactTest, NaNAndOutOfRangeConfidenceIsUnusable)
{
  auto f = fresh_slot("COMPLETE");
  // NaN 置信度：`NaN < x` 恒 false，裸比较会把它当"够"。
  f.confidence = std::nan("");
  EXPECT_EQ(f.staleness_reason(kNow, {}), "LOW_CONFIDENCE");
}

TEST(SlotFactTest, PriorSourceLevelIsUnusableByDefault)
{
  auto f = fresh_slot("COMPLETE");
  // L3_PRIOR 的定义是"只够走近"，用它判"这层对齐了没有"等于拿先验当地观测。
  f.source_level = nmr::SourceLevel::L3_PRIOR;
  EXPECT_EQ(f.staleness_reason(kNow, {}), "SOURCE_LEVEL_TOO_LOW");
}

TEST(SlotFactTest, NeverObservedIsUnusable)
{
  nmr::SlotFact f;
  f.confidence = 0.9F;
  // 时间戳全 0 = 从未观测。
  EXPECT_EQ(f.staleness_reason(kNow, {}), "NEVER_OBSERVED");
}

// ---------------------------------------------------------------------------
// 坐标系
// ---------------------------------------------------------------------------
TEST(FrameTest, MismatchedFrameIsRejected)
{
  auto f = fresh_slot("COMPLETE");
  f.frame_id = "map";  // 视觉事实是 base_link 相对量
  nmr::FactPolicy policy;
  policy.expected_frame_id = "base_link";
  // 差一个旋转的数字不能直接当 base_link 用。
  EXPECT_EQ(f.staleness_reason(kNow, policy), "FRAME_MISMATCH");
}

TEST(FrameTest, EmptyFrameIsAccepted)
{
  auto f = fresh_slot("COMPLETE");
  f.frame_id.clear();
  nmr::FactPolicy policy;
  policy.expected_frame_id = "base_link";
  // 仿真与部分驱动根本不填 frame_id。把空串也拒掉会让任务层在仿真里无法工作；
  // 而"没声明"与"声明了别的"是两件事。
  EXPECT_TRUE(f.staleness_reason(kNow, policy).empty());
}

TEST(FrameTest, EmptyExpectedFrameDisablesCheck)
{
  auto f = fresh_slot("COMPLETE");
  f.frame_id = "map";
  nmr::FactPolicy policy;
  policy.expected_frame_id.clear();
  EXPECT_TRUE(f.staleness_reason(kNow, policy).empty());
}

// ---------------------------------------------------------------------------
// 三值：UNKNOWN != FALSE
// ---------------------------------------------------------------------------
TEST(SlotTruthTest, MatchingStateIsTrue)
{
  const auto f = fresh_slot("COMPLETE");
  EXPECT_EQ(f.truth_for({"COMPLETE"}, kNow, {}), nmr::Truth::TRUE);
}

TEST(SlotTruthTest, NonMatchingStateIsFalse)
{
  const auto f = fresh_slot("EMPTY");
  // 看清了，但不是我想要的状态 -> FALSE（该纠错/换任务）。
  EXPECT_EQ(f.truth_for({"COMPLETE"}, kNow, {}), nmr::Truth::FALSE);
}

TEST(SlotTruthTest, VisionSaysUnknownIsUnknown)
{
  const auto f = fresh_slot("UNKNOWN");
  // 刚出炉的事实也可以是 UNKNOWN（相机被挡住）。这与"过期"不是一回事，
  // 但结论同样是"不知道" ——**绝不能**变成 FALSE。
  EXPECT_EQ(f.truth_for({"COMPLETE"}, kNow, {}), nmr::Truth::UNKNOWN);
}

TEST(SlotTruthTest, EmptyStateIsUnknown)
{
  const auto f = fresh_slot("");
  EXPECT_EQ(f.truth_for({"COMPLETE"}, kNow, {}), nmr::Truth::UNKNOWN);
}

TEST(SlotTruthTest, ExpiredFactIsUnknownNotFalse)
{
  const auto f = fresh_slot("EMPTY", kNow - 60.0);
  // 这是整套语义最重要的一条：过期 = "我现在不知道"，不是"我看清它不合格"。
  // 把过期当 FALSE 会让任务层去"纠正"一个可能完全正常的现场。
  EXPECT_EQ(f.truth_for({"COMPLETE"}, kNow, {}), nmr::Truth::UNKNOWN);
}

TEST(SlotTruthTest, UnknownAndFalseAreDistinguishable)
{
  // 同样的提问，两种完全不同的失败必须能区分开。
  const auto unknown = fresh_slot("UNKNOWN");
  const auto wrong = fresh_slot("EMPTY");
  EXPECT_NE(unknown.truth_for({"COMPLETE"}, kNow, {}), wrong.truth_for({"COMPLETE"}, kNow, {}));
}

// ---------------------------------------------------------------------------
// 塔事实
// ---------------------------------------------------------------------------
TEST(TowerFactTest, TopFaceCodesMapCorrectly)
{
  auto f = fresh_tower();
  f.top_face_code = 1;
  EXPECT_EQ(f.top_face(), nmr::TopFace::RED);
  f.top_face_code = 2;
  EXPECT_EQ(f.top_face(), nmr::TopFace::BLUE);
  f.top_face_code = 3;
  EXPECT_EQ(f.top_face(), nmr::TopFace::MIXED);
  f.top_face_code = 0;
  EXPECT_EQ(f.top_face(), nmr::TopFace::UNKNOWN);
  // 未知编码不能猜成 MIXED：MIXED 会让行为树放弃这 40/80 分，而未知只该触发重测。
  f.top_face_code = 99;
  EXPECT_EQ(f.top_face(), nmr::TopFace::UNKNOWN);
}

TEST(TowerFactTest, ScoringTeamCodes)
{
  auto f = fresh_tower();
  f.scoring_team_code = 1;
  EXPECT_EQ(f.scoring_team(), nmr::Team::RED);
  f.scoring_team_code = 2;
  EXPECT_EQ(f.scoring_team(), nmr::Team::BLUE);
  f.scoring_team_code = 0;
  EXPECT_FALSE(f.scoring_team().has_value());
  f.scoring_team_code = 7;
  EXPECT_FALSE(f.scoring_team().has_value());
}

TEST(TowerFactTest, ToSiteUsesLevelNotSlotName)
{
  auto f = fresh_tower();
  f.slot_id = "l1_public_1";
  f.level = "L2";  // 名字像 L1，实际是 L2
  const auto site = f.to_site();
  ASSERT_TRUE(site.has_value());
  // 区域必须按 level 判，不能按名字猜。
  EXPECT_EQ(site->zone, nmr::Zone::L2);
  EXPECT_TRUE(site->is_public);
}

TEST(TowerFactTest, ToSiteReturnsNulloptWhenZoneUnrecognised)
{
  auto f = fresh_tower();
  f.level.clear();  // 缺 level
  f.slot_id = "mystery";
  // 猜错的区域会让守卫做出错误的区域判定，比拒绝更危险。
  EXPECT_FALSE(f.to_site().has_value());
}

TEST(TowerFactTest, ToSiteCarriesPrecisionFlagsVerbatim)
{
  auto f = fresh_tower();
  f.alignment_verified = true;
  f.alignment_precise = false;
  const auto site = f.to_site();
  ASSERT_TRUE(site.has_value());
  // 三个标记必须原样带过去。任何"合并成一个合格标记"的处理
  // 都会丢掉 S0 建立的"粗判 vs 精测"区分。
  EXPECT_TRUE(site->alignment_verified);
  EXPECT_FALSE(site->alignment_precise);
}

// ---------------------------------------------------------------------------
// 层间对齐：σ 感知判定
// ---------------------------------------------------------------------------
TEST(AlignmentTruthTest, CleanAlignmentIsTrue)
{
  const auto f = fresh_alignment(0.001, 0.001, 0.001);
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::TRUE);
}

TEST(AlignmentTruthTest, PointEstimateBeyondToleranceIsFalse)
{
  const auto f = fresh_alignment(0.020, 0.000, 0.001);
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::FALSE);
}

TEST(AlignmentTruthTest, BorderlineWithLargeSigmaIsUnknown)
{
  // 10 mm 门限、点估计 9.9 mm、σ=6 mm。
  // 这正是 P0 里写明的那条要求："不要让一个测量值刚好是 9.9 mm 的结果就直接宣布安全"。
  const auto f = fresh_alignment(0.0099, 0.000, 0.006);
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, NaNSigmaIsUnknownNotZero)
{
  auto f = fresh_alignment(0.001, 0.001, 0.001);
  f.center_uncertainty_m = std::nan("");
  // 视觉侧约定：不可估计的自由度用 NaN，**不是 0**。
  // 把 NaN 当 0 等于宣布"不确定度为零"，那是最危险的一种谎报。
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, InfiniteOrNegativeSigmaIsUnknown)
{
  auto f = fresh_alignment();
  f.center_uncertainty_m = std::numeric_limits<double>::infinity();
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
  f.center_uncertainty_m = -1.0;
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, InvalidIsUnknown)
{
  auto f = fresh_alignment();
  f.valid = false;  // LOWER/UPPER_UNOBSERVABLE
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, MissingEdgeEvidenceIsUnknown)
{
  auto f = fresh_alignment(0.001, 0.001, 0.001);
  // valid=true 但 edge_alignment_valid=false：只代表中心/偏航/支撑合格，
  // 棱线证据缺席。此时"对齐了没有"的答案是"不知道"，不是 TRUE。
  f.edge_alignment_valid = false;
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, ConflictingEvidenceIsUnknown)
{
  auto f = fresh_alignment(0.001, 0.001, 0.001);
  f.edge_evidence_conflict = true;
  // 边线证据与中心证据互相矛盾 -> 不挑一个信。
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, ExpiredAlignmentIsUnknown)
{
  auto f = fresh_alignment(0.001, 0.001, 0.001);
  f.stamp = stamp_at(kNow - 5.0);
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

TEST(AlignmentTruthTest, NonFiniteOffsetIsUnknown)
{
  auto f = fresh_alignment();
  f.dx_m = std::nan("");
  EXPECT_EQ(f.alignment_truth(kNow, {}, 0.010), nmr::Truth::UNKNOWN);
}

// ---------------------------------------------------------------------------
// Freshness 分类
// ---------------------------------------------------------------------------
TEST(FreshnessTest, NeverFreshStale)
{
  EXPECT_EQ(nmr::classify_freshness(false, 0.0, 1.0), nmr::Freshness::NEVER);
  EXPECT_EQ(nmr::classify_freshness(true, 0.5, 1.0), nmr::Freshness::FRESH);
  EXPECT_EQ(nmr::classify_freshness(true, 2.0, 1.0), nmr::Freshness::STALE);
  // 边界包含。
  EXPECT_EQ(nmr::classify_freshness(true, 1.0, 1.0), nmr::Freshness::FRESH);
}

TEST(FreshnessTest, NonFiniteAgeIsStale)
{
  EXPECT_EQ(nmr::classify_freshness(true, std::nan(""), 1.0), nmr::Freshness::STALE);
  EXPECT_EQ(nmr::classify_freshness(true, std::numeric_limits<double>::infinity(), 1.0),
            nmr::Freshness::STALE);
}

TEST(FactStampClock, FutureStampIsNotFresh)
{
  using nvwa::mission::FactStamp;
  using nvwa::mission::kClockSkewToleranceS;

  FactStamp stamp;
  stamp.observed_at_s = 100.0;

  // 观测在"未来" 1 s：龄期必须是 +inf（必然过期），绝不能是 0。
  EXPECT_TRUE(std::isinf(stamp.age_s(99.0)));
  EXPECT_TRUE(stamp.clock_skew_ahead(99.0));

  // 容差以内的负龄期（正常时钟抖动/传输延迟）-> 夹 0，不判超前。
  EXPECT_DOUBLE_EQ(stamp.age_s(100.0 - 0.2), 0.0);
  EXPECT_FALSE(stamp.clock_skew_ahead(100.0 - 0.2));

  // 正好在容差边界：仍算正常抖动。
  EXPECT_DOUBLE_EQ(stamp.age_s(100.0 - kClockSkewToleranceS), 0.0);
  EXPECT_FALSE(stamp.clock_skew_ahead(100.0 - kClockSkewToleranceS));

  // 刚越过边界：判过期（+inf），并报告时钟超前。
  EXPECT_TRUE(std::isinf(stamp.age_s(100.0 - kClockSkewToleranceS - 0.01)));
  EXPECT_TRUE(stamp.clock_skew_ahead(100.0 - kClockSkewToleranceS - 0.01));

  // 正常过去时刻：龄期照常计算。
  EXPECT_DOUBLE_EQ(stamp.age_s(101.0), 1.0);
  EXPECT_FALSE(stamp.clock_skew_ahead(101.0));
}

static_assert(
  nvwa::mission::kClockSkewToleranceS ==
    nvwa::facts::kObservationFutureToleranceS,
  "任务层时钟容差必须来自 nvwa_facts 的单一来源");

TEST(FactStampClock, ToleranceComesFromSingleSource)
{
  // 运行期也断言一次：防止有人把它改成运行时变量后 static_assert 失效。
  EXPECT_DOUBLE_EQ(
    nvwa::mission::kClockSkewToleranceS,
    nvwa::facts::kObservationFutureToleranceS);
}
