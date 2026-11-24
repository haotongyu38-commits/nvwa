// 精确放置单入口授权（R1-3 / P0-2）的判定测试。
//
// 这组用例的核心不是"能通过"，而是**每一类失败必须落在正确的档位上**：
//   * 没测到      -> UNKNOWN_UNOBSERVABLE（换视角，不是放歪了）
//   * 测到了但旧了 -> UNKNOWN_STALE
//   * 测到了但证据不足 -> UNKNOWN_INSUFFICIENT_EVIDENCE
//   * **测得**超限 -> MEASURED_OUT_OF_TOLERANCE（唯一给 FALSE 的档）
// 把"看不清"错判成"放歪了"，行为树就会在同一处重放一层 —— 那是真实会掉分的动作。
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "nvwa_br_mission_runner/placement_gate.hpp"

namespace {
using nvwa::facts::SourceLevel;
using nvwa::facts::TruthValue;
using nvwa::mission::authorize_placement;
using nvwa::mission::PlacementDecision;
using nvwa::mission::PlacementInput;
using nvwa::mission::PlacementVerdict;
using nvwa::mission::PostActionDecision;
using nvwa::mission::PostActionVerdict;
using nvwa::mission::verify_placement_after_action;

PlacementInput good()
{
  PlacementInput in;
  in.observed_at_s = 100.0;
  in.now_s = 100.02;          // 20 ms 前测的，在 pose_max_age_s=0.10 以内
  in.max_age_s = 0.10;
  in.clock_skew = false;
  in.alignment_valid = true;
  in.structure_usable = true;
  in.rule_eligible = true;
  // 精放要求位姿已在车体系（光轴系不能直接当车前/车左用）
  in.pose_frame_in_robot_frame = true;
  in.source_level = SourceLevel::L0_ROI_3D;
  in.edge_alignment_valid = true;
  in.edge_evidence_conflict = false;
  in.center_offset_m = 0.002;
  in.center_uncertainty_m = 0.001;   // 2σ = 0.004 < tol=0.010
  in.tolerance_m = 0.010;
  return in;
}

void expect_unknown(const PlacementDecision & d, PlacementVerdict verdict, const char * reason)
{
  EXPECT_EQ(d.truth, TruthValue::UNKNOWN) << "原因码：" << d.reason;
  EXPECT_EQ(d.verdict, verdict) << "原因码：" << d.reason;
  EXPECT_EQ(d.reason, std::string(reason));
  EXPECT_FALSE(d.may_issue_motion);
}
}  // namespace

TEST(PlacementGate, ShadowModeNeverAuthorizesMotion)
{
  const PlacementDecision shadow = authorize_placement(good(), /*shadow_mode=*/true);
  EXPECT_EQ(shadow.truth, TruthValue::TRUE);
  EXPECT_EQ(shadow.verdict, PlacementVerdict::PASSED);
  EXPECT_EQ(shadow.reason, std::string("PASSED_SHADOW"));
  EXPECT_FALSE(shadow.may_issue_motion);

  // 显式关闭 shadow 后才授权 —— 这一步必须是人来做的决定。
  const PlacementDecision live = authorize_placement(good(), /*shadow_mode=*/false);
  EXPECT_EQ(live.truth, TruthValue::TRUE);
  EXPECT_TRUE(live.may_issue_motion);
}

TEST(PlacementGate, MeasuredOffsetBeyondToleranceIsFalse)
{
  PlacementInput in = good();
  in.center_offset_m = 0.015;   // > tol 0.010
  const PlacementDecision d = authorize_placement(in, false);
  EXPECT_EQ(d.truth, TruthValue::FALSE);
  EXPECT_EQ(d.verdict, PlacementVerdict::MEASURED_OUT_OF_TOLERANCE);
  // 判 FALSE 也不代表可以动：纠错是另一件事，要重新观测后走完整链路。
  EXPECT_FALSE(d.may_issue_motion);
}

TEST(PlacementGate, TimeProblemsAreStaleNotOutOfTolerance)
{
  PlacementInput expired = good();
  expired.now_s = 100.5;   // 500 ms 前测的
  const PlacementDecision d1 = authorize_placement(expired, false);
  expect_unknown(d1, PlacementVerdict::UNKNOWN_STALE, "OBSERVATION_EXPIRED");

  PlacementInput skewed = good();
  skewed.clock_skew = true;
  // 时钟错乱必须优先于"过期"，且原因码可区分——排查方向完全不同。
  skewed.now_s = 200.0;
  const PlacementDecision d2 = authorize_placement(skewed, false);
  expect_unknown(d2, PlacementVerdict::UNKNOWN_STALE, "CLOCK_SKEW");

  PlacementInput no_clock = good();
  no_clock.now_s = std::nan("");
  const PlacementDecision d3 = authorize_placement(no_clock, false);
  expect_unknown(d3, PlacementVerdict::UNKNOWN_STALE, "TIME_UNUSABLE");
}

TEST(PlacementGate, UnusableStructureBlocksEvenWithFreshAlignment)
{
  PlacementInput in = good();
  in.structure_usable = false;
  expect_unknown(
    authorize_placement(in, false), PlacementVerdict::UNKNOWN_STALE,
    "STRUCTURE_NOT_USABLE");
}

TEST(PlacementGate, RuleIneligibilityIsNotAnObservationProblem)
{
  PlacementInput in = good();
  in.rule_eligible = false;
  const PlacementDecision d = authorize_placement(in, false);
  expect_unknown(d, PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "RULE_NOT_ELIGIBLE");
  EXPECT_TRUE(d.recommended_next_observation.empty());
}

TEST(PlacementGate, NoAlignmentIsUnobservableAndSuggestsBetterView)
{
  PlacementInput in = good();
  in.alignment_valid = false;
  const PlacementDecision d = authorize_placement(in, false);
  expect_unknown(d, PlacementVerdict::UNKNOWN_UNOBSERVABLE, "ALIGNMENT_UNOBSERVABLE");
  EXPECT_EQ(d.recommended_next_observation, std::string("OBSERVE_FROM_BETTER_VIEW"));
}

TEST(PlacementGate, EvidenceQualityGapsAreInsufficientEvidence)
{
  PlacementInput not_l0 = good();
  not_l0.source_level = SourceLevel::L1_2D_DEPTH;
  expect_unknown(
    authorize_placement(not_l0, false), PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE,
    "NEED_HIGHER_QUALITY_VIEW");

  PlacementInput no_edge = good();
  no_edge.edge_alignment_valid = false;
  expect_unknown(
    authorize_placement(no_edge, false), PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE,
    "NO_EDGE_EVIDENCE");

  PlacementInput conflict = good();
  conflict.edge_evidence_conflict = true;
  expect_unknown(
    authorize_placement(conflict, false), PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE,
    "EVIDENCE_CONFLICT");

  // NaN 不确定度是"不可估计"，绝不能当 0（当 0 就等于宣布完美精度）。
  PlacementInput nan_sigma = good();
  nan_sigma.center_uncertainty_m = std::nan("");
  expect_unknown(
    authorize_placement(nan_sigma, false), PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE,
    "UNCERTAINTY_UNKNOWN");

  PlacementInput neg_sigma = good();
  neg_sigma.center_uncertainty_m = -0.001;
  expect_unknown(
    authorize_placement(neg_sigma, false), PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE,
    "UNCERTAINTY_UNKNOWN");

  PlacementInput nan_geometry = good();
  nan_geometry.center_offset_m = std::nan("");
  expect_unknown(
    authorize_placement(nan_geometry, false), PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE,
    "GEOMETRY_UNKNOWN");
}

TEST(PlacementGate, TwoSigmaBoundaryIsUncertainNotPassedAndNotFailed)
{
  PlacementInput in = good();
  in.center_offset_m = 0.006;        // 未超 0.010
  in.center_uncertainty_m = 0.003;   // 但 0.006 + 2*0.003 = 0.012 > 0.010
  const PlacementDecision d = authorize_placement(in, false);
  expect_unknown(d, PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "UNCERTAIN_BOUNDARY");
  EXPECT_EQ(d.recommended_next_observation, std::string("REOBSERVE_SAME_VIEW"));

  // 不确定度更小、上界仍在容差内 -> 才允许 PASSED。
  PlacementInput tight = good();
  tight.center_offset_m = 0.006;
  tight.center_uncertainty_m = 0.001;   // 0.008 <= 0.010
  EXPECT_EQ(authorize_placement(tight, false).verdict, PlacementVerdict::PASSED);
}

TEST(PlacementGate, EarlierFailuresTakePrecedence)
{
  // 同时"结构不可用"和"测偏"：必须报结构问题，不能报 MEASURED_OUT_OF_TOLERANCE。
  PlacementInput in = good();
  in.structure_usable = false;
  in.center_offset_m = 0.050;
  expect_unknown(
    authorize_placement(in, false), PlacementVerdict::UNKNOWN_STALE,
    "STRUCTURE_NOT_USABLE");
}

// ---------------------------------------------------------------------------
// 动作之后：发送完成 != 真实完成
// ---------------------------------------------------------------------------
namespace {
PlacementInput good_after(const PlacementInput & pre, double dt_s = 2.0, double offset_m = 0.002)
{
  PlacementInput post = pre;
  post.observed_at_s = pre.observed_at_s + dt_s;
  post.now_s = pre.observed_at_s + dt_s + 0.02;
  post.center_offset_m = offset_m;
  return post;
}
}  // namespace

TEST(PlacementGate, ConfirmedOnlyWhenPostActionObservationPasses)
{
  const PlacementInput pre = good();
  const PostActionDecision d = verify_placement_after_action(pre, good_after(pre), true);
  EXPECT_EQ(d.truth, TruthValue::TRUE);
  EXPECT_EQ(d.verdict, PostActionVerdict::CONFIRMED);
  EXPECT_FALSE(d.retry_placement);
}

TEST(PlacementGate, ActionSuccessWithoutReobservationIsNotSuccess)
{
  const PlacementInput pre = good();
  // 事后观测用的还是动作前那一刻的数据 —— 等于没复测。
  PlacementInput post = pre;
  const PostActionDecision d = verify_placement_after_action(pre, post, true);
  EXPECT_EQ(d.truth, TruthValue::UNKNOWN);
  EXPECT_EQ(d.verdict, PostActionVerdict::UNKNOWN_NOT_REOBSERVED);
  EXPECT_EQ(d.reason, "POST_OBSERVATION_NOT_NEWER");
  EXPECT_TRUE(d.retry_placement);
}

TEST(PlacementGate, ActionFailureIsNotPlacementWrong)
{
  const PlacementInput pre = good();
  const PostActionDecision d = verify_placement_after_action(pre, good_after(pre), false);
  EXPECT_EQ(d.truth, TruthValue::UNKNOWN);   // 卡住 != 放歪
  EXPECT_EQ(d.verdict, PostActionVerdict::ACTION_FAILED);
  EXPECT_TRUE(d.retry_placement);
}

TEST(PlacementGate, PostActionMeasuredOffsetIsWrong)
{
  const PlacementInput pre = good();
  const PostActionDecision d =
    verify_placement_after_action(pre, good_after(pre, 2.0, 0.050), true);
  EXPECT_EQ(d.truth, TruthValue::FALSE);
  EXPECT_EQ(d.verdict, PostActionVerdict::PLACEMENT_WRONG);
  EXPECT_TRUE(d.retry_placement);
}

TEST(PlacementGate, PostActionUnobservableIsNotConfirmed)
{
  const PlacementInput pre = good();
  PlacementInput post = good_after(pre);
  post.alignment_valid = false;              // 动作后看不清了
  const PostActionDecision d = verify_placement_after_action(pre, post, true);
  EXPECT_EQ(d.truth, TruthValue::UNKNOWN);
  EXPECT_EQ(d.verdict, PostActionVerdict::UNKNOWN_NOT_REOBSERVED);
}

TEST(PlacementGate, PreconditionNotPassedMeansNoVerification)
{
  PlacementInput pre = good();
  pre.center_offset_m = 0.050;               // 事前就已经超限
  const PostActionDecision d = verify_placement_after_action(pre, good_after(pre), true);
  EXPECT_EQ(d.truth, TruthValue::UNKNOWN);
  EXPECT_EQ(d.verdict, PostActionVerdict::UNKNOWN_PRECONDITION_NOT_PASSED);
}

// ---------------- 坐标系契约（审查项 10）----------------

TEST(PlacementGate, PoseInCameraOpticalFrameIsNotAuthorized)
{
  // 光轴系 (x右/y下/z前) 与新消息契约并存时，最容易犯的错就是直接拿 x 当前向。
  // 门控必须挡住，并且给出可执行的下一步（补安装标定），而不是换个视角再看。
  PlacementInput in = good();
  in.pose_frame_in_robot_frame = false;
  const PlacementDecision decision = authorize_placement(in, /*shadow_mode=*/false);
  expect_unknown(
    decision, PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "POSE_FRAME_NOT_ROBOT");
  EXPECT_EQ(decision.recommended_next_observation, std::string("DECLARE_CAMERA_MOUNT"));
}

TEST(PlacementGate, RobotFramePoseStillRequiresEverythingElse)
{
  // 坐标对了也不能绕过其他条件：等级不够仍然不许动。
  PlacementInput in = good();
  in.source_level = SourceLevel::L1_2D_DEPTH;
  EXPECT_EQ(
    authorize_placement(in, false).reason, std::string("NEED_HIGHER_QUALITY_VIEW"));
}

TEST(PlacementGate, DefaultConstructedInputIsNeverAuthorized)
{
  // 新的必要条件默认必须是 false：默认值不许悄悄放行。
  PlacementInput in;
  in.observed_at_s = 100.0;
  in.now_s = 100.0;
  in.max_age_s = 1.0;
  in.structure_usable = true;
  in.rule_eligible = true;
  EXPECT_FALSE(in.pose_frame_in_robot_frame);
  EXPECT_FALSE(authorize_placement(in, false).may_issue_motion);
}
