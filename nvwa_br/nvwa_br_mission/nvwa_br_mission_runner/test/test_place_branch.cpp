// 放置分支：门控必须在提交之前生效，且 UNKNOWN 不许放行。
#include <gtest/gtest.h>

#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "nvwa_br_mission_runner/place_branch.hpp"

namespace {
namespace nmr = nvwa::mission;
using nvwa::facts::SourceLevel;
using nvwa::facts::TruthValue;

class CountingTransport final : public nmr::ActionTransport
{
public:
  bool submit(const nmr::ActionRequest & request, const nmr::GoalToken & token) override
  {
    ++submit_count;
    last_kind = request.kind;
    tokens.push_back(token);
    return true;
  }
  void cancel(const nmr::GoalToken &) override { ++cancel_count; }
  std::optional<nmr::ActionOutcome> poll() override { return std::nullopt; }

  int submit_count = 0;
  int cancel_count = 0;
  std::string last_kind;
  std::vector<nmr::GoalToken> tokens;
};

nmr::PlacementInput good_input(double now_s = 100.02)
{
  nmr::PlacementInput in;
  in.observed_at_s = 100.0;
  in.now_s = now_s;
  in.max_age_s = 0.10;
  in.alignment_valid = true;
  in.structure_usable = true;
  in.rule_eligible = true;
  // 精放要求位姿已在车体系（光轴系 x右/y下/z前 不能直接当前向/左向用）
  in.pose_frame_in_robot_frame = true;
  in.source_level = SourceLevel::L0_ROI_3D;
  in.edge_alignment_valid = true;
  in.center_offset_m = 0.002;
  in.center_uncertainty_m = 0.001;
  in.tolerance_m = 0.010;
  return in;
}

nmr::PostCheck always_true_post_check()
{
  return [](const nmr::Blackboard &, double now_s) {
    nmr::PostCheckResult r;
    r.truth = nmr::Truth::TRUE;
    r.evidence.observed_at_s = now_s;
    r.evidence.received_s = now_s;
    return r;
  };
}

struct Harness
{
  std::shared_ptr<CountingTransport> transport = std::make_shared<CountingTransport>();
  std::shared_ptr<nmr::PlacementDecision> decision = std::make_shared<nmr::PlacementDecision>();
  nmr::Blackboard bb;
  nmr::PlacementInput input = good_input();

  nmr::NodePtr build(bool shadow)
  {
    nmr::PlaceBranchOptions opts;
    opts.name = "place_layer";
    opts.request.kind = "PLACE";
    opts.request.target_id = "tower_l1_l0";
    opts.request.goal_timeout_s = 4.0;
    opts.budget.timeout_s = 2.0;
    opts.budget.post_check_window_s = 0.5;
    opts.transport = transport;
    opts.post_check = always_true_post_check();
    opts.last_decision = decision;
    opts.shadow_mode = shadow;
    opts.gather_precondition = [this](const nmr::Blackboard &, const nmr::TickContext &) {
      return input;
    };
    return nmr::make_place_branch(std::move(opts));
  }
};

// shadow 模式下门控**永远不授权动作**，但必须记录"本来会授权"。
TEST(PlaceBranch, ShadowModeRecordsButNeverSubmits)
{
  Harness h;
  auto node = h.build(/*shadow=*/true);
  node->tick(h.bb, nmr::TickContext{100.02, 0});
  EXPECT_EQ(h.transport->submit_count, 0);
  EXPECT_EQ(h.decision->truth, TruthValue::TRUE);
  EXPECT_EQ(h.decision->verdict, nmr::PlacementVerdict::PASSED);
  EXPECT_EQ(h.decision->reason, "PASSED_SHADOW");
  EXPECT_FALSE(h.decision->may_issue_motion);
}

TEST(PlaceBranch, AuthorizedGateSubmitsExactlyOnce)
{
  Harness h;
  auto node = h.build(/*shadow=*/false);
  node->tick(h.bb, nmr::TickContext{100.02, 0});
  EXPECT_EQ(h.transport->submit_count, 1);
  EXPECT_EQ(h.transport->last_kind, "PLACE");
  EXPECT_TRUE(h.decision->may_issue_motion);
}

// 看不清 = 不许动。这是整个门控最核心的一条。
TEST(PlaceBranch, UnobservablePreconditionNeverSubmits)
{
  Harness h;
  h.input.alignment_valid = false;
  auto node = h.build(/*shadow=*/false);
  node->tick(h.bb, nmr::TickContext{100.02, 0});
  EXPECT_EQ(h.transport->submit_count, 0);
  EXPECT_EQ(h.decision->truth, TruthValue::UNKNOWN);
  EXPECT_EQ(h.decision->verdict, nmr::PlacementVerdict::UNKNOWN_UNOBSERVABLE);
}

// 测得超限 = FALSE，也不许动（要被纠错，不是"再放一次就好"）。
TEST(PlaceBranch, MeasuredOutOfToleranceNeverSubmits)
{
  Harness h;
  h.input.center_offset_m = 0.050;
  auto node = h.build(/*shadow=*/false);
  node->tick(h.bb, nmr::TickContext{100.02, 0});
  EXPECT_EQ(h.transport->submit_count, 0);
  EXPECT_EQ(h.decision->truth, TruthValue::FALSE);
  EXPECT_EQ(h.decision->verdict, nmr::PlacementVerdict::MEASURED_OUT_OF_TOLERANCE);
}

TEST(PlaceBranch, StaleObservationNeverSubmits)
{
  Harness h;
  h.input = good_input(/**now=*/105.0);
  h.input.observed_at_s = 104.8;          // 200ms 前测的，超过 max_age=0.10
  auto node = h.build(/*shadow=*/false);
  node->tick(h.bb, nmr::TickContext{105.0, 0});
  EXPECT_EQ(h.transport->submit_count, 0);
  EXPECT_EQ(h.decision->verdict, nmr::PlacementVerdict::UNKNOWN_STALE);
}

// 构造期的三道防线：缺事实来源 / 缺后验 / 缺 transport 都不许构造出来。
TEST(PlaceBranch, ConstructionRequiresGateTransportAndPostCheck)
{
  nmr::PlaceBranchOptions opts;
  opts.request.kind = "PLACE";
  opts.budget.timeout_s = 1.0;
  EXPECT_THROW(nmr::make_place_branch(opts), std::invalid_argument);  // 全空

  opts.transport = std::make_shared<CountingTransport>();
  EXPECT_THROW(nmr::make_place_branch(opts), std::invalid_argument);  // 缺后验与前置

  opts.post_check = always_true_post_check();
  EXPECT_THROW(nmr::make_place_branch(opts), std::invalid_argument);  // 缺前置

  opts.gather_precondition = [](const nmr::Blackboard &, const nmr::TickContext &) {
    return good_input();
  };
  EXPECT_NO_THROW(nmr::make_place_branch(opts));
}
}  // namespace
