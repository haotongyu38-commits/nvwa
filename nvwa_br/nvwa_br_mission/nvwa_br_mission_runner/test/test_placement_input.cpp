// 门控输入的生产装配（审查项 10）。
//
// 门控逻辑本身由 test_placement_gate.cpp 覆盖；这里只回答一个问题：
// **黑板里的真实事实有没有被正确搬进 PlacementInput**。
// 改造前生产代码根本不装配它（只有测试自己拼），等于门控没接上线。
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "nvwa_br_mission_runner/placement_input.hpp"

namespace {
using nvwa::facts::SourceLevel;
using nvwa::mission::AlignmentFact;
using nvwa::mission::TowerFact;
using nvwa::facts::TruthValue;
using nvwa::mission::authorize_placement;
using nvwa::mission::Blackboard;
using nvwa::mission::gather_placement_input;
using nvwa::mission::PlacementPolicy;
using nvwa::mission::PlacementVerdict;

constexpr double kNow = 100.0;
const std::string kTower = "l1_public_1";

AlignmentFact alignment_fact()
{
  AlignmentFact fact;
  fact.stamp.observed_at_s = kNow - 0.02;
  fact.stamp.received_s = kNow - 0.02;
  fact.frame_id = "base_link";
  fact.tower_slot = kTower;
  fact.confidence = 0.90F;
  fact.dx_m = 0.003;
  fact.dy_m = 0.004;
  fact.valid = true;
  fact.source_level = SourceLevel::L0_ROI_3D;
  fact.edge_alignment_valid = true;
  fact.edge_evidence_conflict = false;
  fact.center_uncertainty_m = 0.001;
  return fact;
}

TowerFact tower_fact()
{
  TowerFact fact;
  fact.stamp.observed_at_s = kNow - 0.02;
  fact.stamp.received_s = kNow - 0.02;
  fact.frame_id = "base_link";
  fact.confidence = 0.90F;
  fact.source_level = SourceLevel::L0_ROI_3D;
  fact.slot_id = kTower;
  fact.level = "L1";
  fact.structurally_complete = true;
  fact.state_name = "STACKED_2";
  return fact;
}

PlacementPolicy strict_policy()
{
  PlacementPolicy policy;
  policy.max_age_s = 0.30;
  policy.pose_frame_in_robot_frame = false;  // 仓库现状：没有安装标定
  return policy;
}

PlacementPolicy robot_frame_policy()
{
  PlacementPolicy policy = strict_policy();
  policy.pose_frame_in_robot_frame = true;
  return policy;
}

Blackboard blackboard_with_facts()
{
  Blackboard bb;
  bb.ingest_towers({tower_fact()}, tower_fact().stamp, kNow);
  bb.ingest_alignment(alignment_fact(), kNow);
  return bb;
}
}  // namespace

TEST(PlacementInput, MapsBlackboardFactsIntoGateInput)
{
  const Blackboard bb = blackboard_with_facts();
  const auto in =
    gather_placement_input(bb, kTower, kNow, 0.010, true, robot_frame_policy());
  EXPECT_DOUBLE_EQ(in.now_s, kNow);
  EXPECT_DOUBLE_EQ(in.observed_at_s, kNow - 0.02);
  EXPECT_TRUE(in.alignment_valid);
  EXPECT_TRUE(in.structure_usable);
  EXPECT_EQ(in.source_level, SourceLevel::L0_ROI_3D);
  EXPECT_TRUE(in.edge_alignment_valid);
  EXPECT_NEAR(in.center_offset_m, 0.005, 1e-9) << '偏移必须由 dx/dy 合成，不能只取一个轴';
  EXPECT_DOUBLE_EQ(in.center_uncertainty_m, 0.001);
  EXPECT_DOUBLE_EQ(in.tolerance_m, 0.010);
}

TEST(PlacementInput, MissingAlignmentLeavesObservationTimeUnknown)
{
  Blackboard bb;
  bb.ingest_towers({tower_fact()}, tower_fact().stamp, kNow);
  const auto in = gather_placement_input(bb, kTower, kNow, 0.010, true, robot_frame_policy());
  EXPECT_FALSE(in.alignment_valid);
  EXPECT_TRUE(std::isnan(in.observed_at_s))
    << '没有观测就必须是未知时刻，不能写成 now_s';
}

TEST(PlacementInput, StaleAlignmentIsRejectedEndToEnd)
{
  Blackboard bb = blackboard_with_facts();
  const auto in =
    gather_placement_input(bb, kTower, kNow + 5.0, 0.010, true, robot_frame_policy());
  const auto decision = authorize_placement(in, /*shadow_mode=*/false);
  EXPECT_FALSE(decision.may_issue_motion);
  EXPECT_EQ(decision.reason, std::string("OBSERVATION_EXPIRED"));
}

TEST(PlacementInput, CurrentRepoPolicyNeverAuthorizesBecauseFrameIsOptical)
{
  // 仓库现状：没有相机安装标定 -> 位姿仍是光轴系。即使其他条件全好，也不许动。
  const Blackboard bb = blackboard_with_facts();
  const auto in = gather_placement_input(bb, kTower, kNow, 0.010, true, strict_policy());
  EXPECT_FALSE(in.pose_frame_in_robot_frame);
  const auto decision = authorize_placement(in, /*shadow_mode=*/false);
  EXPECT_FALSE(decision.may_issue_motion);
  EXPECT_EQ(decision.reason, std::string("POSE_FRAME_NOT_ROBOT"));
  EXPECT_EQ(decision.verdict, PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE);
}

TEST(PlacementInput, RuleIneligibleIsCarriedThrough)
{
  const Blackboard bb = blackboard_with_facts();
  const auto in = gather_placement_input(bb, kTower, kNow, 0.010, false, robot_frame_policy());
  EXPECT_FALSE(in.rule_eligible);
  EXPECT_EQ(authorize_placement(in, false).reason, std::string("RULE_NOT_ELIGIBLE"));
}
