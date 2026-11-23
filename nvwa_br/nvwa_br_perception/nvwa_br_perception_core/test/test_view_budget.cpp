// 视角规划器与节拍账测试。
//
// 这两块的性质是"用几何与规则算出来的结论"，所以测试的写法是**断言结论**而不是
// 断言实现细节：
//
// * 头部相机 1.28 m 看不到 1.50 m 的塔顶 -> 规划器必须给出"腕部举高"的候选；
// * 臂展 0.95 m + 肩高 0.75 m -> 1.70 m 的中央基座座孔**物理上够不到**，
//   规划器必须诚实地说"不行"，并给出原因码 OUT_OF_REACH（这是整套方案最重要的边界）；
// * 节拍账必须承认"1 塔 + 五色石"违规（3.6.1 保护法则是资格而不是加分项）；
// * "2 塔 + 五色石"必须算出**超时**，并给出"需要提速到多少倍"。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/budget.hpp"
#include "nvwa_br_perception_core/view.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::Vec3;
using nvwa::perception::BudgetPlanner;
using nvwa::perception::CylinderObstacle;
using nvwa::perception::Scenario;
using nvwa::perception::segment_hits_cylinder;
using nvwa::perception::ViewGoal;
using nvwa::perception::ViewPlanner;

// ---------------------------------------------------------------------------
// 视角规划器
// ---------------------------------------------------------------------------
class ViewPlannerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    config_ = nvwa::perception::test_support::make_config();
    // 规划器参数与算子门限必须来自**同一份配置**：可观测域由 operators 派生，
    // 这样 vision.yaml 调了 O_slot 的视角上限，规划器立刻跟着变。
    planner_ = std::make_unique<ViewPlanner>(config_.view, config_.operators);
    // 相机安装高度用方案里的实测值；内参 fx 取头部相机的配置值。
    planner_->set_camera_heights({{"head", 1.28}, {"wrist", 1.30}});
    planner_->set_intrinsics_fx(config_.cameras.head.intrinsics.fx);
  }

  ViewPlanner planner_with_arm(double reach_m) const
  {
    nvwa::facts::config::ViewPlannerConfig view_config = config_.view;
    view_config.arm_reach_m = reach_m;
    ViewPlanner planner(view_config, config_.operators);
    planner.set_camera_heights({{"head", 1.28}, {"wrist", 1.30}});
    planner.set_intrinsics_fx(config_.cameras.head.intrinsics.fx);
    return planner;
  }

  nvwa::facts::config::VisionConfig config_;
  std::unique_ptr<ViewPlanner> planner_;
};

TEST_F(ViewPlannerTest, BoxOnFloorUsesHead)
{
  const Vec3 target{0.9, 0.0, nvwa::facts::rules::FOUNDATION.max_edge_m()};
  const std::vector<ViewGoal> goals = planner_->plan("box", target);
  ASSERT_FALSE(goals.empty()) << planner_->diagnose("box", target);
  EXPECT_EQ(goals.front().camera, "head");
  EXPECT_NEAR(goals.front().camera_height_m, 1.28, 1e-3);
  // 头部相机不举臂，因此不该出现"需举臂"的提示。
  EXPECT_EQ(goals.front().notes.find("举臂"), std::string::npos);
}

TEST_F(ViewPlannerTest, TowerTopRequiresWristLift)
{
  const Vec3 target{
    1.3, 0.35,
    nvwa::facts::rules::FIELD.l1_build_floor_z_m() +
      nvwa::facts::rules::TOWER.total_height_m()};
  const std::vector<ViewGoal> goals = planner_->plan("top", target);
  ASSERT_FALSE(goals.empty()) << planner_->diagnose("top", target);
  EXPECT_EQ(goals.front().camera, "wrist");
  EXPECT_GT(goals.front().camera_height_m, target.z);
  EXPECT_NE(goals.front().notes.find("举臂"), std::string::npos);
  // 视角必须落在 O_top 的允许区间内（斜视才能看到竖直的纯色面）。
  EXPECT_GE(goals.front().gamma_deg, 15.0);
  EXPECT_LE(goals.front().gamma_deg, 55.0);
}

TEST_F(ViewPlannerTest, CentralBaseHoleIsOutOfReach)
{
  const Vec3 target{1.3, 0.0, nvwa::facts::rules::FIELD.central_base_rim_z_m()};
  EXPECT_TRUE(planner_->plan("hole", target).empty()) << "0.95 m 臂展不应能俯视 1.70 m 的座孔";
  const std::string diagnose = planner_->diagnose("hole", target);
  EXPECT_NE(diagnose.find("OUT_OF_REACH"), std::string::npos) << diagnose;
}

TEST_F(ViewPlannerTest, LongerArmMakesHoleFeasible)
{
  const ViewPlanner planner = planner_with_arm(1.15);
  const Vec3 target{1.3, 0.0, nvwa::facts::rules::FIELD.central_base_rim_z_m()};
  EXPECT_FALSE(planner.plan("hole", target).empty()) << planner.diagnose("hole", target);
}

TEST_F(ViewPlannerTest, OccludingTowerFiltersCandidates)
{
  const Vec3 target{1.3, 0.35, nvwa::facts::rules::FOUNDATION.max_edge_m()};
  const std::vector<ViewGoal> free_goals = planner_->plan("box", target);
  const CylinderObstacle blocker =
    CylinderObstacle::for_tower(Vec3{1.3, 0.35 - 0.8, 0.0}, 0.6, 0.9, "挡住的塔");
  const std::vector<ViewGoal> blocked = planner_->plan("box", target, std::nullopt, {blocker});

  EXPECT_LT(blocked.size(), free_goals.size()) << "有障碍时可行视角数应变少";
  for (const ViewGoal & goal : blocked) {
    // 规划器自己的判据：相机光心 -> 目标 的视线不得穿过圆柱（含安全间隙）。
    const Vec3 camera{goal.base_position.x, goal.base_position.y, goal.camera_height_m};
    EXPECT_FALSE(segment_hits_cylinder(camera, target, blocker, config_.view.min_clearance_m))
      << "规划器给出了被遮挡的视角：" << goal.to_json();
  }
}

TEST_F(ViewPlannerTest, SlotProfileUsesHead)
{
  const Vec3 target{1.3, 0.35, nvwa::facts::rules::FIELD.l1_build_floor_z_m()};
  const std::vector<ViewGoal> goals = planner_->plan("slot", target);
  ASSERT_FALSE(goals.empty()) << planner_->diagnose("slot", target);
  std::set<std::string> cameras;
  for (const ViewGoal & goal : goals) {
    cameras.insert(goal.camera);
  }
  EXPECT_NE(cameras.find("head"), cameras.end());
}

TEST_F(ViewPlannerTest, UnknownOperatorThrows)
{
  EXPECT_THROW(planner_->plan("no_such_operator", Vec3{1.0, 0.0, 0.5}), std::out_of_range);
}

TEST_F(ViewPlannerTest, DomainsAgreeWithOperatorConfig)
{
  const auto & domains = planner_->domains();
  ASSERT_EQ(domains.size(), 6U);

  // --- 有配置项的四个算子：γ 上下限 / 像素门限逐项对齐 ---
  EXPECT_DOUBLE_EQ(domains.at("box").min_view_angle_deg, 0.0);
  EXPECT_DOUBLE_EQ(domains.at("box").max_view_angle_deg, config_.operators.box.max_view_angle_deg);
  EXPECT_EQ(domains.at("box").min_pixels, config_.operators.box.min_top_pixels);

  EXPECT_DOUBLE_EQ(domains.at("top").min_view_angle_deg, config_.operators.top.min_view_angle_deg);
  EXPECT_DOUBLE_EQ(domains.at("top").max_view_angle_deg, config_.operators.top.max_view_angle_deg);
  EXPECT_GT(domains.at("top").min_view_angle_deg, 0.0);   // 塔顶必须斜视

  EXPECT_DOUBLE_EQ(domains.at("slot").min_view_angle_deg, 0.0);
  EXPECT_DOUBLE_EQ(domains.at("slot").max_view_angle_deg, config_.operators.slot.max_view_angle_deg);

  EXPECT_DOUBLE_EQ(domains.at("hole").min_view_angle_deg, 0.0);
  EXPECT_DOUBLE_EQ(domains.at("hole").max_view_angle_deg, config_.operators.hole.max_view_angle_deg);

  // --- 维度、遮挡要求、首选相机：与方案表一致（这些是几何事实，不是可调参数） ---
  EXPECT_DOUBLE_EQ(domains.at("box").target_size_m, nvwa::facts::rules::FOUNDATION.max_edge_m());
  EXPECT_DOUBLE_EQ(domains.at("top").target_size_m, nvwa::facts::rules::TOP.max_edge_m());
  EXPECT_TRUE(domains.at("box").requires_above);
  EXPECT_TRUE(domains.at("top").requires_above);
  EXPECT_TRUE(domains.at("hole").requires_above);
  EXPECT_FALSE(domains.at("slot").requires_above);
  EXPECT_EQ(domains.at("top").preferred_camera, "wrist");
  EXPECT_EQ(domains.at("slot").preferred_camera, "head");

  // --- 单一真值来源：默认可观测域 == 由"配置默认值"派生出来的那一份 ---
  const auto from_defaults =
    nvwa::perception::domains_from_operator_config(nvwa::facts::config::OperatorsConfig{});
  const auto documented = nvwa::perception::default_domains();
  ASSERT_EQ(from_defaults.size(), documented.size());
  for (const auto & entry : from_defaults) {
    ASSERT_EQ(documented.count(entry.first), 1U) << entry.first;
    EXPECT_DOUBLE_EQ(documented.at(entry.first).min_view_angle_deg, entry.second.min_view_angle_deg)
      << entry.first;
    EXPECT_DOUBLE_EQ(documented.at(entry.first).max_view_angle_deg, entry.second.max_view_angle_deg)
      << entry.first;
    EXPECT_EQ(documented.at(entry.first).min_pixels, entry.second.min_pixels) << entry.first;
  }

  // --- 改配置，域必须跟着变（否则就是抄了一份数字，而不是派生） ---
  nvwa::facts::config::OperatorsConfig changed = config_.operators;
  changed.top.min_view_angle_deg = 20.0;
  changed.top.max_view_angle_deg = 40.0;
  changed.slot.max_view_angle_deg = 48.0;
  changed.hole.max_view_angle_deg = 18.0;
  changed.box.min_top_pixels = 1234;
  ViewPlanner changed_planner(config_.view, changed);
  const auto & changed_domains = changed_planner.domains();
  EXPECT_DOUBLE_EQ(changed_domains.at("top").min_view_angle_deg, 20.0);
  EXPECT_DOUBLE_EQ(changed_domains.at("top").max_view_angle_deg, 40.0);
  EXPECT_DOUBLE_EQ(changed_domains.at("slot").max_view_angle_deg, 48.0);
  EXPECT_DOUBLE_EQ(changed_domains.at("hole").max_view_angle_deg, 18.0);
  EXPECT_EQ(changed_domains.at("box").min_pixels, 1234);

  // --- 便捷构造：整份 VisionConfig 进来，规划器参数与门限一起取 ---
  const ViewPlanner from_config = ViewPlanner::from_vision_config(config_);
  EXPECT_DOUBLE_EQ(from_config.domains().at("slot").max_view_angle_deg,
                   config_.operators.slot.max_view_angle_deg);
  EXPECT_DOUBLE_EQ(from_config.config().arm_reach_m, config_.view.arm_reach_m);
}

TEST(ObservabilityDomain, GammaIsUndefinedBelowTarget)
{
  const auto domains = nvwa::perception::default_domains();
  const nvwa::perception::ObservabilityDomain & box = domains.at("box");
  EXPECT_FALSE(box.gamma_for(1.28, 1.50, 0.8).has_value());
  ASSERT_TRUE(box.gamma_for(1.28, 0.35, 0.93).has_value());
  EXPECT_NEAR(*box.gamma_for(1.28, 0.35, 0.93), 45.0, 0.5);
}

TEST(CylinderObstacle, SegmentHitRespectsHeight)
{
  const CylinderObstacle obstacle =
    CylinderObstacle::for_tower(Vec3{0.0, 0.0, 0.0}, 0.6, 0.9, "tower");
  EXPECT_NEAR(obstacle.radius_m, 0.5 * std::sqrt(2.0) / 2.0, 1e-9);
  // 从塔的正上方跨越：高度在圆柱之上（1.6 > 0.6+0.9）-> 不算遮挡。
  EXPECT_FALSE(segment_hits_cylinder(Vec3{-1.0, 0.0, 1.6}, Vec3{1.0, 0.0, 1.6}, obstacle, 0.0));
  // 平穿塔身 -> 遮挡。
  EXPECT_TRUE(segment_hits_cylinder(Vec3{-1.0, 0.0, 0.8}, Vec3{1.0, 0.0, 0.8}, obstacle, 0.0));
  // 远离塔且不相交 -> 不遮挡。
  EXPECT_FALSE(segment_hits_cylinder(Vec3{-1.0, 2.0, 0.8}, Vec3{1.0, 2.0, 0.8}, obstacle, 0.0));
}

// ---------------------------------------------------------------------------
// 节拍账
// ---------------------------------------------------------------------------
class BudgetTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    config_ = nvwa::perception::test_support::make_config();
    planner_ = std::make_unique<BudgetPlanner>(config_.budget);
  }

  Scenario scenario_by_name(const std::string & name) const
  {
    for (const Scenario & item : planner_->scenarios()) {
      if (item.name == name) {
        return item;
      }
    }
    ADD_FAILURE() << "情景表里没有 " << name;
    return Scenario{};
  }

  nvwa::facts::config::VisionConfig config_;
  std::unique_ptr<BudgetPlanner> planner_;
};

TEST_F(BudgetTest, TowerCycleIsTwoTrips)
{
  const nvwa::perception::TowerCycle cycle = planner_->tower_cycle("L1");
  int transfer_trips = 0;
  for (const nvwa::perception::Leg & leg : cycle.legs) {
    if (leg.name.find("传递区") != std::string::npos) {
      ++transfer_trips;
    }
  }
  EXPECT_EQ(transfer_trips, 2) << "应有两趟往返传递区";
  EXPECT_GT(cycle.total_s(), 0.0);
  EXPECT_GT(cycle.scalable_s(), 0.0);
  EXPECT_GT(cycle.fixed_s(), 0.0);
  EXPECT_NEAR(cycle.scalable_s() + cycle.fixed_s(), cycle.total_s(), 1e-9);
  // scaled(1.0) 必须等于原始总时长（反解公式的自洽性）。
  EXPECT_NEAR(cycle.scaled(1.0), cycle.total_s(), 1e-9);
}

TEST_F(BudgetTest, L2CycleCountsBothStairs)
{
  const nvwa::perception::TowerCycle l1 = planner_->tower_cycle("L1", false);
  const nvwa::perception::TowerCycle l2 = planner_->tower_cycle("L2", false);
  int stair_legs = 0;
  for (const nvwa::perception::Leg & leg : l2.legs) {
    if (leg.name.find("阶梯") != std::string::npos) {
      ++stair_legs;
    }
  }
  EXPECT_EQ(stair_legs, 2);
  EXPECT_GT(l2.total_s(), l1.total_s());
  // 非首趟的账里不该出现"上坡道"：机器人开赛后一直在 L1/L2 作业，不再反复下去。
  for (const nvwa::perception::Leg & leg : l1.legs) {
    EXPECT_EQ(leg.name.find("坡道"), std::string::npos) << "非首趟不应再算坡道";
  }
}

TEST_F(BudgetTest, StoneWithoutProtectionIsIllegal)
{
  const Scenario illegal = scenario_by_name("1 塔 + 石");
  EXPECT_FALSE(illegal.legal);
  EXPECT_FALSE(illegal.feasible());
  EXPECT_TRUE(illegal.with_stone);
}

TEST_F(BudgetTest, TwoTowersWithStoneExceedsMatchTime)
{
  const Scenario scenario = scenario_by_name("2 塔 + 石");
  EXPECT_TRUE(scenario.legal);
  EXPECT_GT(scenario.total_s, scenario.budget_s);
  const double factor = planner_->required_scale({"L1", "L1"}, true);
  EXPECT_LT(factor, 1.0) << "需要提速（factor < 1）";
  EXPECT_GT(factor, 0.5) << "但不应要求离谱的 2 倍提速";
}

TEST_F(BudgetTest, SingleTowerFits)
{
  const Scenario scenario = scenario_by_name("1 塔（L1）");
  EXPECT_TRUE(scenario.feasible());
  EXPECT_GT(scenario.slack_s(), 0.0);
}

TEST_F(BudgetTest, ReportMentionsRuleClauses)
{
  const std::string report = planner_->report();
  for (const std::string clause : {"3.1.2", "3.4.4", "3.6.1", "8.1.5"}) {
    EXPECT_NE(report.find(clause), std::string::npos) << "报告缺少条号 " << clause;
  }
  // 报告里必须出现三种判定，否则等于没结论。
  EXPECT_NE(report.find("违规"), std::string::npos);
  EXPECT_NE(report.find("超时"), std::string::npos);
  EXPECT_NE(report.find("可行"), std::string::npos);
}

TEST_F(BudgetTest, RequiredScaleHandlesZeroScalable)
{
  nvwa::facts::config::BudgetConfig config = config_.budget;
  config.pick_s = 0.0;
  config.flip_s = 0.0;
  config.place_layer_s = 0.0;
  config.verify_layer_s = 0.0;
  config.verify_tower_s = 0.0;
  config.stone_pick_s = 0.0;
  config.stone_align_s = 0.0;
  const BudgetPlanner planner(config);
  const double factor = planner.required_scale({"L1"}, false);
  EXPECT_TRUE(std::isinf(factor)) << factor;
}

TEST_F(BudgetTest, ScenarioTableKeepsIllegalCombinations)
{
  const std::vector<Scenario> scenarios = planner_->scenarios();
  ASSERT_GE(scenarios.size(), 6U);
  bool illegal_seen = false;
  bool best_combo_seen = false;
  for (const Scenario & scenario : scenarios) {
    if (!scenario.legal) {
      illegal_seen = true;
      EXPECT_FALSE(scenario.feasible());
    }
    if (scenario.name == "2 塔 + 石") {
      best_combo_seen = true;
      EXPECT_TRUE(scenario.legal);
    }
  }
  EXPECT_TRUE(illegal_seen);
  EXPECT_TRUE(best_combo_seen);
}

TEST_F(BudgetTest, ScenarioLevelsAreUppercased)
{
  const Scenario scenario = planner_->scenario("probe", {"l1", "l2"}, false);
  ASSERT_EQ(scenario.towers.size(), 2U);
  EXPECT_EQ(scenario.towers[0], "L1");
  EXPECT_EQ(scenario.towers[1], "L2");
  EXPECT_DOUBLE_EQ(scenario.budget_s, planner_->match_s());
}
}  // namespace
