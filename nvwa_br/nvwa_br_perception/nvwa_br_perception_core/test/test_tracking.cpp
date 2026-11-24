// 时序融合与 2D 关联测试（对应 Python 侧的 tracking.py / botsort.py 行为）。
//
// 这一层的价值全在"稳定"上，所以用例都针对**不稳定**的具体表现：
// * 单帧噪声直接驱动动作        -> 断言置信度按帧数 ramp；
// * 相邻两帧位置跳变被平均成中间值 -> 断言 EMA 系数与"跳太远视为新目标"；
// * 轨迹 id 在 int 与 str 之间摇摆 -> 断言统一成 track-001；
// * 低分框凭空造出轨迹 id       -> 断言 ByteTrack 的"低置信度只续命不新建"。
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/botsort.hpp"
#include "nvwa_br_perception_core/tracking.hpp"

namespace
{
using nvwa::facts::PieceKind;
using nvwa::facts::PieceObservation;
using nvwa::facts::Pose3;
using nvwa::facts::Vec3;
using nvwa::perception::BoTSortRealtimeTracker;
using nvwa::perception::BoxDetection;
using nvwa::perception::PieceTracker;
using nvwa::perception::TrackAssignment;

bool is_three_digit_track_id(const std::string & track_id)
{
  if (track_id.size() != 9U) {
    return false;
  }
  if (track_id.compare(0, 6, "track-") != 0) {
    return false;
  }
  for (std::size_t index = 6; index < track_id.size(); ++index) {
    if (track_id[index] < '0' || track_id[index] > '9') {
      return false;
    }
  }
  return true;
}

PieceObservation make_piece(
  const std::string & slot_id, double x, double confidence, PieceKind kind = PieceKind::HEAVY_350,
  const std::optional<std::array<int, 4>> & bbox = std::nullopt)
{
  PieceObservation piece;
  piece.id = slot_id;
  piece.kind = kind;
  piece.color = nvwa::facts::TeamColor::RED;
  piece.pose = Pose3{Vec3{x, 0.0, 0.175}, 0.0, 0.0, 0.0, "base_link"};
  piece.top_pose = Pose3{Vec3{x, 0.0, 0.35}, 0.0, 0.0, 0.0, "base_link"};
  piece.dimensions = nvwa::facts::Dimensions{0.35, 0.35, 0.35};
  piece.confidence = confidence;
  piece.source_level = nvwa::facts::SourceLevel::L0_ROI_3D;
  piece.stamp_s = 0.0;
  piece.image_bbox = bbox;
  return piece;
}

// ---------------------------------------------------------------------------
// PieceTracker：EMA + 多帧确认 + 轨迹身份
// ---------------------------------------------------------------------------
TEST(PieceTracker, EmptyInputIsSafeAndResetLeavesNoStaleTracks)
{
  PieceTracker tracker;
  EXPECT_TRUE(tracker.update({}, 0.0).empty());
  EXPECT_EQ(tracker.track_count(), 0U);
  tracker.reset_slot("transfer_01");
  tracker.reset();
  EXPECT_EQ(tracker.track_count(), 0U);
}

TEST(PieceTracker, TrackIdsAreFormattedConsistently)
{
  PieceTracker tracker;
  const std::vector<PieceObservation> first =
    tracker.update({make_piece("transfer_01", 0.9, 0.9)}, 0.0);
  ASSERT_EQ(first.size(), 1U);
  EXPECT_EQ(first[0].track_id, "track-001");
  // 严格三位零填充："track-1"/"track-01" 一律不接受。
  EXPECT_TRUE(is_three_digit_track_id(first[0].track_id)) << first[0].track_id;

  // 本帧只看到 transfer_02：**只有本帧看到的轨迹才会被返回**（未看到的只是
  // missed 传播，留在内部等它自己消失）。这条语义守的是"被取走的件不能继续出现在事实里"。
  const std::vector<PieceObservation> second =
    tracker.update({make_piece("transfer_02", 1.5, 0.9)}, 0.1);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_EQ(second[0].id, "transfer_02");
  EXPECT_EQ(second[0].track_id, "track-002");
  EXPECT_TRUE(is_three_digit_track_id(second[0].track_id)) << second[0].track_id;

  // 再看到 transfer_01 时必须仍然是原轨迹的编号（身份不能漂）。
  const std::vector<PieceObservation> third =
    tracker.update({make_piece("transfer_01", 0.9, 0.9)}, 0.2);
  ASSERT_EQ(third.size(), 1U);
  EXPECT_EQ(third[0].id, "transfer_01");
  EXPECT_EQ(third[0].track_id, "track-001");
}

TEST(PieceTracker, ConfidenceRampsWithConfirmationFrames)
{
  nvwa::facts::config::TrackingConfig config;
  config.min_confirmation_frames = 2;
  PieceTracker tracker(config);

  const std::vector<PieceObservation> first =
    tracker.update({make_piece("transfer_01", 0.9, 0.8)}, 0.0);
  ASSERT_EQ(first.size(), 1U);
  EXPECT_NEAR(first[0].confidence, 0.4, 1e-9);  // 0.8 * (1/2)

  const std::vector<PieceObservation> second =
    tracker.update({make_piece("transfer_01", 0.9, 0.8)}, 0.2);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_NEAR(second[0].confidence, 0.8, 1e-9);  // 第 2 帧 -> ramp = 1.0
}

TEST(PieceTracker, EmaSmoothsPosition)
{
  nvwa::facts::config::TrackingConfig config;
  config.ema_alpha = 0.55;
  PieceTracker tracker(config);

  tracker.update({make_piece("transfer_01", 0.9, 1.0)}, 0.0);
  const std::vector<PieceObservation> second =
    tracker.update({make_piece("transfer_01", 1.0, 1.0)}, 0.2);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_NEAR(second[0].pose.position.x, 0.9 * 0.45 + 1.0 * 0.55, 1e-9);
}

TEST(PieceTracker, IncompatibleJumpStartsNewTrack)
{
  nvwa::facts::config::TrackingConfig config;
  config.association_distance_m = 0.14;
  PieceTracker tracker(config);

  const std::vector<PieceObservation> first =
    tracker.update({make_piece("transfer_01", 0.9, 1.0)}, 0.0);
  ASSERT_EQ(first[0].track_id, "track-001");

  const std::vector<PieceObservation> second =
    tracker.update({make_piece("transfer_01", 1.5, 1.0)}, 0.2);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_EQ(second[0].track_id, "track-002");
  EXPECT_NEAR(second[0].pose.position.x, 1.5, 1e-9);
}

TEST(PieceTracker, DifferentKindsNeverMerge)
{
  nvwa::facts::config::TrackingConfig config;
  config.association_distance_m = 0.14;
  PieceTracker tracker(config);

  tracker.update({make_piece("transfer_01", 0.9, 1.0)}, 0.0);
  const std::vector<PieceObservation> second =
    tracker.update({make_piece("transfer_01", 0.9, 1.0, PieceKind::TOP_200)}, 0.2);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_EQ(second[0].track_id, "track-002");
  EXPECT_EQ(second[0].kind, PieceKind::TOP_200);
}

TEST(PieceTracker, MissedFramesPruneTrack)
{
  nvwa::facts::config::TrackingConfig config;
  config.max_missed_frames = 3;
  PieceTracker tracker(config);

  tracker.update({make_piece("transfer_01", 0.9, 1.0)}, 0.0);
  ASSERT_EQ(tracker.track_count(), 1U);
  for (int index = 0; index < config.max_missed_frames; ++index) {
    EXPECT_TRUE(tracker.update({}, 0.1 * (index + 1)).empty());
    EXPECT_EQ(tracker.track_count(), 1U) << "还没到淘汰阈值";
  }
  EXPECT_TRUE(tracker.update({}, 1.0).empty());
  EXPECT_EQ(tracker.track_count(), 0U) << "超过 max_missed_frames 必须淘汰";
}

TEST(PieceTracker, MissingBboxDegradesPerPiece)
{
  nvwa::facts::config::TrackingConfig config;
  config.backend = "botsort";
  PieceTracker tracker(config);

  const PieceObservation with_box = make_piece(
    "transfer_01", 0.9, 0.9, PieceKind::HEAVY_350, std::array<int, 4>{{100, 100, 200, 200}});
  const PieceObservation without_box = make_piece("transfer_02", 1.5, 0.9);

  const std::vector<PieceObservation> first = tracker.update({with_box, without_box}, 0.0);
  // (1) 整帧不失败：两件都有事实。
  ASSERT_EQ(first.size(), 2U);
  std::string boxed_track;
  std::string unboxed_track;
  for (const PieceObservation & piece : first) {
    if (piece.id == "transfer_01") {
      boxed_track = piece.track_id;
    } else if (piece.id == "transfer_02") {
      unboxed_track = piece.track_id;
    }
  }
  EXPECT_TRUE(is_three_digit_track_id(boxed_track)) << boxed_track;
  EXPECT_TRUE(is_three_digit_track_id(unboxed_track)) << unboxed_track;
  // (3) 两个编号源不撞号。
  EXPECT_NE(boxed_track, unboxed_track);

  // (2) 只降级该件：下一帧两件都还在，有框那件保持 2D 关联的 id，缺框那件保持几何 id。
  const PieceObservation with_box_next = make_piece(
    "transfer_01", 0.92, 0.9, PieceKind::HEAVY_350, std::array<int, 4>{{102, 101, 202, 201}});
  const PieceObservation without_box_next = make_piece("transfer_02", 1.52, 0.9);
  const std::vector<PieceObservation> second = tracker.update({with_box_next, without_box_next}, 0.2);
  ASSERT_EQ(second.size(), 2U);
  for (const PieceObservation & piece : second) {
    if (piece.id == "transfer_01") {
      EXPECT_EQ(piece.track_id, boxed_track) << "有框的件必须继续走 2D 关联，不能被缺框件带偏";
    } else if (piece.id == "transfer_02") {
      EXPECT_EQ(piece.track_id, unboxed_track) << "缺框件的几何 id 也不该每帧变";
    }
  }
  // 两件都被确认过两帧 -> 置信度已 ramp 到满值。
  EXPECT_NEAR(second[0].confidence, 0.9, 1e-9);
  EXPECT_NEAR(second[1].confidence, 0.9, 1e-9);
}

// ---------------------------------------------------------------------------
// BoTSortRealtimeTracker：两阶段 IoU 关联
// ---------------------------------------------------------------------------
TEST(BoTSort, KeepsTrackAcrossFrames)
{
  nvwa::facts::config::TrackingConfig config;
  BoTSortRealtimeTracker tracker(config);

  BoxDetection detection;
  detection.slot_id = "transfer_01";
  detection.tlbr = std::array<double, 4>{{100.0, 100.0, 200.0, 200.0}};
  detection.score = 0.9;
  detection.class_id = 1;

  const std::vector<TrackAssignment> first = tracker.update({detection});
  ASSERT_EQ(first.size(), 1U);
  ASSERT_EQ(tracker.track_count(), 1U);

  detection.tlbr = std::array<double, 4>{{102.0, 101.0, 202.0, 201.0}};  // 亚像素级抖动
  const std::vector<TrackAssignment> second = tracker.update({detection});
  ASSERT_EQ(second.size(), 1U);
  EXPECT_EQ(second[0].track_id, first[0].track_id);
  EXPECT_EQ(second[0].hits, 2);
  EXPECT_EQ(tracker.track_count(), 1U);
}

TEST(BoTSort, LowConfidenceDoesNotCreateTrack)
{
  nvwa::facts::config::TrackingConfig config;
  BoTSortRealtimeTracker tracker(config);

  BoxDetection detection;
  detection.slot_id = "transfer_01";
  detection.tlbr = std::array<double, 4>{{100.0, 100.0, 200.0, 200.0}};
  detection.score = 0.3;  // 0.2 <= 0.3 < 0.5
  detection.class_id = 1;

  EXPECT_TRUE(tracker.update({detection}).empty());
  EXPECT_EQ(tracker.track_count(), 0U);
}

TEST(BoTSort, DoesNotMatchAcrossClasses)
{
  nvwa::facts::config::TrackingConfig config;
  BoTSortRealtimeTracker tracker(config);

  BoxDetection heavy;
  heavy.slot_id = "transfer_01";
  heavy.tlbr = std::array<double, 4>{{100.0, 100.0, 200.0, 200.0}};
  heavy.score = 0.9;
  heavy.class_id = 1;
  const std::vector<TrackAssignment> first = tracker.update({heavy});
  ASSERT_EQ(first.size(), 1U);

  BoxDetection top = heavy;
  top.slot_id = "transfer_02";
  top.class_id = 2;
  const std::vector<TrackAssignment> second = tracker.update({top});
  ASSERT_EQ(second.size(), 1U);
  EXPECT_NE(second[0].track_id, first[0].track_id) << "跨品类必须新建轨迹，不能复用";
  EXPECT_EQ(tracker.track_count(), 2U);
}

TEST(BoTSort, DistantBoxesGetSeparateTracks)
{
  nvwa::facts::config::TrackingConfig config;
  BoTSortRealtimeTracker tracker(config);

  BoxDetection left;
  left.slot_id = "transfer_01";
  left.tlbr = std::array<double, 4>{{0.0, 0.0, 50.0, 50.0}};
  left.score = 0.9;
  left.class_id = 1;

  BoxDetection right = left;
  right.slot_id = "transfer_02";
  right.tlbr = std::array<double, 4>{{500.0, 500.0, 550.0, 550.0}};

  const std::vector<TrackAssignment> assignments = tracker.update({left, right});
  ASSERT_EQ(assignments.size(), 2U);
  EXPECT_NE(assignments[0].track_id, assignments[1].track_id);
  EXPECT_EQ(tracker.track_count(), 2U);
}

TEST(BoTSort, PrunesLostTracks)
{
  nvwa::facts::config::TrackingConfig config;
  config.max_missed_frames = 2;
  BoTSortRealtimeTracker tracker(config);

  BoxDetection detection;
  detection.slot_id = "transfer_01";
  detection.tlbr = std::array<double, 4>{{100.0, 100.0, 200.0, 200.0}};
  detection.score = 0.9;
  detection.class_id = 1;
  tracker.update({detection});
  ASSERT_EQ(tracker.track_count(), 1U);

  for (int index = 0; index < config.max_missed_frames; ++index) {
    tracker.update({});
    EXPECT_EQ(tracker.track_count(), 1U);
  }
  tracker.update({});
  EXPECT_EQ(tracker.track_count(), 0U);
}
}  // namespace

TEST(PieceTrackerBlend, StampFollowsTheOlderObservation)
{
  PieceObservation previous;
  previous.pose.position = nvwa::facts::Vec3{0.0, 0.0, 0.0};
  previous.stamp_s = 10.0;
  PieceObservation current = previous;
  current.pose.position = nvwa::facts::Vec3{0.10, 0.0, 0.0};
  current.stamp_s = 12.0;

  const PieceObservation merged = nvwa::perception::PieceTracker::blend(previous, current, 0.5);
  // 位置仍是加权结果，但时刻必须是旧的那个。
  EXPECT_NEAR(merged.pose.position.x, 0.05, 1e-9);
  EXPECT_DOUBLE_EQ(merged.stamp_s, 10.0);
}


TEST(PieceTrackerBlend, ContinuousTrackingDoesNotFreezeTheStamp)
{
  // 回归：曾经用 min(previous.stamp_s, current.stamp_s) 做融合时刻，那是单调取小，
  // 首帧之后 stamp 永久冻结 -> 龄期只增不减 -> 任何被连续跟踪超过 pose_max_age_s 的件
  // 都会永久被 apply_age_gate 判为过期（conf=0 / L3_PRIOR / graspable=false）。
  // 这里要求：连续观测时融合时刻随帧推进，滞后有界。
  nvwa::perception::PieceTracker tracker;
  const double dt = 0.1;  // 10 Hz
  double last_stamp = 0.0;
  for (int index = 0; index < 30; ++index) {
    const double stamp = 100.0 + static_cast<double>(index) * dt;
    PieceObservation piece = make_piece("transfer_01", 0.0, 0.9);
    piece.stamp_s = stamp;
    const std::vector<PieceObservation> stable = tracker.update({piece}, stamp);
    ASSERT_EQ(stable.size(), 1U) << "第 " << index << " 帧丢了轨迹";
    last_stamp = stable.front().stamp_s;
  }
  // 推进到最后一帧附近（滞后不超过一两帧），而不是冻结在 100.0。
  EXPECT_GT(last_stamp, 100.0 + 25.0 * dt);
  const double newest = 100.0 + 29.0 * dt;
  EXPECT_LE(last_stamp, newest);
  // alpha=0.55 时平均滞后 (1-a)/a*dt ≈ 0.82*dt，远小于 pose_max_age_s(0.10)。
  EXPECT_LT(newest - last_stamp, 2.0 * dt);
}

TEST(PieceTrackerBlend, LongGapResetsInsteadOfBlendingStaleData)
{
  // 断链（相邻两次观测间隔超过 blend_max_gap_s）时**不能**融合：
  // 把 0.5 s 前的样本 EMA 进来，得到的是一条"时刻很旧 + 位置掺了旧数据"的事实，
  // 龄期门控随后把它判过期，表现为"能看到方块但永远不可抓"。
  // 正确行为：按新目标处理，位置与时刻都只来自当前帧。
  nvwa::perception::PieceTracker tracker;
  PieceObservation first = make_piece("transfer_01", 0.0, 0.9);
  first.stamp_s = 10.0;
  tracker.update({first}, 10.0);

  PieceObservation second = make_piece("transfer_01", 0.40, 0.9);
  second.stamp_s = 10.5;  // 断链 0.5 s，远大于 blend_max_gap_s(0.15)
  const std::vector<PieceObservation> stable = tracker.update({second}, 10.5);
  ASSERT_EQ(stable.size(), 1U);
  // 时刻就是当前帧（不掺旧数据），位置也还是当前帧的位置（没有被 EMA 拉向 0.0）。
  EXPECT_DOUBLE_EQ(stable.front().stamp_s, 10.5);
  EXPECT_NEAR(stable.front().pose.position.x, 0.40, 1e-9);
}

namespace
{
// 以固定帧率连续喂帧，返回最后一条稳定事实与它的"有效龄期滞后"。
struct RateRun
{
  nvwa::perception::common::PieceObservation last;
  double last_measurement_stamp = 0.0;
  double lag_s = 0.0;
  int stable_frames = 0;
};

RateRun run_at_rate(int fps, int frames, double pose_max_age_s = 0.0)
{
  nvwa::facts::config::TrackingConfig config;
  config.frame_rate = fps;
  config.max_blend_lag_s = pose_max_age_s;
  nvwa::perception::PieceTracker tracker(config);
  const double dt = 1.0 / static_cast<double>(fps);
  RateRun run;
  for (int index = 0; index < frames; ++index) {
    const double stamp = 100.0 + static_cast<double>(index) * dt;
    PieceObservation piece = make_piece("transfer_01", 0.0, 0.9);
    piece.stamp_s = stamp;
    const std::vector<PieceObservation> stable = tracker.update({piece}, stamp);
    if (!stable.empty()) {
      run.last = stable.front();
      run.last_measurement_stamp = stamp;
      ++run.stable_frames;
    }
  }
  run.lag_s = run.last_measurement_stamp - run.last.stamp_s;
  return run;
}
}  // namespace

// 帧率扫描：这是 5/15/30 FPS 三种部署配置的回归基线。
// 重点不是"跑通"，而是把两件事同时钉住：
//   1. 断链阈值必须随帧率走（kBlendGapFrames/frame_rate），否则 5 FPS 下每帧都被
//      判断链，多帧确认永远凑不满，标准件永远形不成稳定轨迹；
//   2. 融合不能让事实过期 —— 新鲜度是硬要求，平滑只是质量优化，冲突时平滑退让。
TEST(PieceTrackerRates, TrackingAt5HzKeepsConfidenceButGivesUpSmoothing)
{
  const RateRun run = run_at_rate(5, 20, /*pose_max_age_s=*/0.10);
  EXPECT_EQ(run.stable_frames, 20);
  // 20 帧全部留下 -> 轨迹没有被误判断链（否则 hits 会被重置、置信度停在 0.45）。
  EXPECT_NEAR(run.last.confidence, 0.9, 1e-9);
  // 5 FPS 下 EMA 滞后 (1-a)/a*dt ≈ 0.164 s，超过 0.10 s 预算 -> 不融合，滞后为 0。
  EXPECT_LT(run.lag_s, 1e-9) << "5 FPS 融合会让事实一出生就过期，必须放弃平滑保住新鲜度";
}

TEST(PieceTrackerRates, TrackingAt15HzBlendsWithinTheAgeBudget)
{
  const RateRun run = run_at_rate(15, 30, /*pose_max_age_s=*/0.10);
  EXPECT_NEAR(run.last.confidence, 0.9, 1e-9);
  // 15 FPS 滞后 ≈ 0.055 s，在预算内 -> 正常融合（滞后 >0 且 < 预算）。
  EXPECT_GT(run.lag_s, 0.0);
  EXPECT_LT(run.lag_s, 0.10);
}

TEST(PieceTrackerRates, TrackingAt30HzBlendsWithinTheAgeBudget)
{
  const RateRun run = run_at_rate(30, 60, /*pose_max_age_s=*/0.10);
  EXPECT_NEAR(run.last.confidence, 0.9, 1e-9);
  EXPECT_GT(run.lag_s, 0.0);
  EXPECT_LT(run.lag_s, 0.10);
}

TEST(PieceTrackerRates, GapThresholdFollowsFrameRate)
{
  nvwa::facts::config::TrackingConfig config;
  config.frame_rate = 5;
  EXPECT_NEAR(nvwa::perception::PieceTracker(config).blend_gap_threshold(), 0.60, 1e-9);
  config.frame_rate = 15;
  EXPECT_NEAR(nvwa::perception::PieceTracker(config).blend_gap_threshold(), 0.20, 1e-9);
  config.frame_rate = 30;
  EXPECT_NEAR(nvwa::perception::PieceTracker(config).blend_gap_threshold(), 0.10, 1e-9);
  // 显式配置优先于自动推导。
  config.frame_rate = 5;
  config.blend_max_gap_s = 0.35;
  EXPECT_DOUBLE_EQ(nvwa::perception::PieceTracker(config).blend_gap_threshold(), 0.35);
}

TEST(PieceTrackerRates, LongGapStillResetsAtLowFrameRate)
{
  nvwa::facts::config::TrackingConfig config;
  config.frame_rate = 5;
  nvwa::perception::PieceTracker tracker(config);
  const double dt = 0.2;
  for (int index = 0; index < 5; ++index) {
    PieceObservation piece = make_piece("transfer_01", 0.0, 0.9);
    piece.stamp_s = 100.0 + static_cast<double>(index) * dt;
    tracker.update({piece}, piece.stamp_s);
  }
  // 断链 3 s：远大于 3 个标称帧间隔（0.6 s）-> 按新目标处理，多帧确认重新开始。
  PieceObservation after_gap = make_piece("transfer_01", 0.0, 0.9);
  after_gap.stamp_s = 100.8 + 3.0;
  const std::vector<PieceObservation> stable = tracker.update({after_gap}, after_gap.stamp_s);
  ASSERT_EQ(stable.size(), 1U);
  EXPECT_NEAR(stable.front().confidence, 0.45, 1e-9) << "断链后应重新计数，只给 1/2 帧的置信度";
}

// 可信事实的判据：置信度与来源等级是**与**关系，任一不满足都不可抓。
TEST(PieceFacts, TrustedFactRequiresGraspable)
{
  PieceObservation piece = make_piece("transfer_01", 0.0, 0.9);
  piece.source_level = nvwa::facts::SourceLevel::L0_ROI_3D;
  EXPECT_TRUE(piece.graspable());

  piece.confidence = 0.29;  // 低于 0.30 门槛
  EXPECT_FALSE(piece.graspable());

  piece.confidence = 0.9;
  piece.source_level = nvwa::facts::SourceLevel::L3_PRIOR;  // 先验等级
  EXPECT_FALSE(piece.graspable());
}

// 过期事实必须由数据本身表达"不可抓"，不能指望每个消费方自己查年龄。
TEST(PieceFacts, ExpiredFactIsNotGraspable)
{
  PieceObservation fresh = make_piece("transfer_01", 0.0, 0.9);
  fresh.source_level = nvwa::facts::SourceLevel::L0_ROI_3D;
  ASSERT_TRUE(fresh.graspable());

  // 与 VisionPipeline::apply_age_gate 的降级结果一致：置信度归零 + L3_PRIOR。
  PieceObservation expired = fresh;
  expired.confidence = 0.0;
  expired.source_level = nvwa::facts::SourceLevel::L3_PRIOR;
  EXPECT_FALSE(expired.graspable());
}
