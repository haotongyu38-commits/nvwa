// V3 规则快照校验（P0-01）。
//
// 目的不是"跑通"，而是**防止规则静默漂移**：任何一个常量被改动、任何一条条号被
// 回退成 V2，这里都会红。每行都带 V3 原文依据，赛后可以直接对照 PDF。
//
// 依据文件：/data/workspace/V3.pdf（修订表版本行 `3  5/11/2026`）
// 差异文档：docs/audit/rules_v3_diff.md
#include <gtest/gtest.h>

#include <string>

#include "nvwa_facts/rules.hpp"

namespace rules = nvwa::facts::rules;

// ---------------------------------------------------------------------------
// 快照版本：改任何一个数值都必须同时改 rules.hpp 的 RULEBOOK_VERSION 与本文件的期望值
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, DeclaresItselfV3)
{
  EXPECT_EQ(std::string(rules::RULEBOOK_VERSION), "V3");
  EXPECT_EQ(std::string(rules::RULEBOOK_REVISION_DATE), "2026-11-05");
}

// ---------------------------------------------------------------------------
// 道具（V3 术语 10/11/12）
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, BlockSpecs)
{
  // 术语 10：350 mm × 350 mm × 350 mm 瓦楞纸盒，重 600 g±20%，红蓝各 20 个
  EXPECT_EQ(rules::FOUNDATION.edge_m, (std::array<double, 3>{{0.350, 0.350, 0.350}}));
  EXPECT_EQ(rules::FOUNDATION.mass_g, (std::array<double, 2>{{480.0, 720.0}}));
  EXPECT_EQ(rules::FOUNDATION.count_total, 20);
  EXPECT_EQ(rules::FOUNDATION.clause, "术语 10");
  // 术语 11：与塔基完全相同的瓦楞纸盒
  EXPECT_EQ(rules::MIDDLE.edge_m, rules::FOUNDATION.edge_m);
  EXPECT_EQ(rules::MIDDLE.mass_g, rules::FOUNDATION.mass_g);
  EXPECT_EQ(rules::MIDDLE.clause, "术语 11");
  // 术语 12：200 mm × 200 mm × 200 mm，重 220 g±20%（-> 176~264 g），4 侧半红半蓝
  EXPECT_EQ(rules::TOP.edge_m, (std::array<double, 3>{{0.200, 0.200, 0.200}}));
  EXPECT_EQ(rules::TOP.mass_g, (std::array<double, 2>{{176.0, 264.0}}));
  EXPECT_EQ(rules::TOP.side_face_pattern, "MIXED");
  EXPECT_EQ(rules::TOP.count_total, 12);
  EXPECT_EQ(rules::TOP.clause, "术语 12");
}

TEST(RulesV3Snapshot, V2MassesAreGone)
{
  // 关键回归：V2 的 200–350 g / 80–150 g 不得再出现（它们会让重量判据整体偏移）。
  EXPECT_NE(rules::FOUNDATION.mass_g, (std::array<double, 2>{{200.0, 350.0}}));
  EXPECT_NE(rules::TOP.mass_g, (std::array<double, 2>{{80.0, 150.0}}));
  // V3 里两个品类仍然可分：塔基下限(480) 高于塔顶上限(264)。
  EXPECT_GT(rules::FOUNDATION.mass_g[0], rules::TOP.mass_g[1]);
}

// ---------------------------------------------------------------------------
// 五色石（V3 术语 13）
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, StoneSpec)
{
  // 直径 207~213 mm，重 260~280 g，V300W 排球
  EXPECT_EQ(rules::STONE_DIAMETER_RANGE_M, (std::array<double, 2>{{0.207, 0.213}}));
  EXPECT_EQ(rules::STONE_MASS_G, (std::array<double, 2>{{260.0, 280.0}}));
  // 单值取中位数，且必须真的落在区间内（防手改成区间外的值）
  EXPECT_NEAR(rules::STONE_DIAMETER_M, 0.210, 1e-12);
  EXPECT_GT(rules::STONE_DIAMETER_M, rules::STONE_DIAMETER_RANGE_M[0]);
  EXPECT_LT(rules::STONE_DIAMETER_M, rules::STONE_DIAMETER_RANGE_M[1]);
}

TEST(RulesV3Snapshot, StoneIsNotV2Ball)
{
  // V2：直径约 200 mm、400–440 g、4 号足球。三项都已变，回退任何一项都会红。
  EXPECT_NE(rules::STONE_DIAMETER_M, 0.200);
  EXPECT_NE(rules::STONE_MASS_G, (std::array<double, 2>{{400.0, 440.0}}));
  EXPECT_GT(rules::STONE_DIAMETER_RANGE_M[0], 0.200);
}

// ---------------------------------------------------------------------------
// 场地（V3 术语 14/15/16/19/20/21）
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, FieldSpec)
{
  EXPECT_NEAR(rules::FIELD.l1_size_m, 6.000, 1e-12);      // 术语 14
  EXPECT_NEAR(rules::FIELD.l1_height_m, 0.600, 1e-12);
  EXPECT_NEAR(rules::FIELD.l1_fence_m, 0.050, 1e-12);     // 围栏厚 50 mm
  EXPECT_NEAR(rules::FIELD.l1_fence_height_m, 0.050, 1e-12);  // 内高 50 mm
  EXPECT_NEAR(rules::FIELD.l2_size_m, 3.000, 1e-12);      // 术语 16
  EXPECT_NEAR(rules::FIELD.l2_height_m, 0.900, 1e-12);    // 高于地面 900
  // 术语 21：中央隔板厚 30 mm、高 50 mm
  EXPECT_NEAR(rules::FIELD.central_divider_thickness_m, 0.030, 1e-12);
  EXPECT_NEAR(rules::FIELD.central_divider_height_m, 0.050, 1e-12);
  // 术语 19：建塔处 500 mm × 500 mm
  EXPECT_NEAR(rules::FIELD.build_zone_edge_m, 0.500, 1e-12);
  // 术语 20：高 800 mm、直径 270 mm、托座直径 180 mm、深**不小于** 60 mm
  EXPECT_NEAR(rules::FIELD.central_base_height_m, 0.800, 1e-12);
  EXPECT_NEAR(rules::FIELD.central_base_diameter_m, 0.270, 1e-12);
  EXPECT_NEAR(rules::FIELD.central_base_hole_diameter_m, 0.180, 1e-12);
  EXPECT_NEAR(rules::FIELD.central_base_hole_depth_m, 0.060, 1e-12);
  // 术语 7：五色石基座高 500 mm、托座深不小于 60 mm
  EXPECT_NEAR(rules::FIELD.stone_base_height_m, 0.500, 1e-12);
  EXPECT_NEAR(rules::FIELD.stone_base_hole_depth_m, 0.060, 1e-12);
}

TEST(RulesV3Snapshot, CentralBaseSocketIsNoLonger100mm)
{
  // V2 写「深 100 mm」，V3 改成「不小于 60 mm」。用 100 mm 当孔径深度做接触判断
  // 会系统性低估"球落进托座"的深度。
  EXPECT_NE(rules::FIELD.central_base_hole_depth_m, 0.100);
  // 球半径 0.105 < 托座半径 0.090？不成立 —— 球半径大于孔半径，球坐在孔口，不穿孔。
  EXPECT_GT(rules::STONE_DIAMETER_M / 2.0, rules::FIELD.central_base_hole_radius_m());
}

// ---------------------------------------------------------------------------
// 全塔（V3 术语 22 + 3.5.2）
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, TowerSpec)
{
  EXPECT_EQ(rules::TOWER.layer_heights_m, (std::array<double, 3>{{0.350, 0.350, 0.200}}));
  EXPECT_EQ(rules::TOWER.layer_edges_m, (std::array<double, 3>{{0.350, 0.350, 0.200}}));
  EXPECT_NEAR(rules::TOWER.total_height_m(), 0.900, 1e-12);
  EXPECT_EQ(rules::TOWER.center_spacings_m(), (std::array<double, 2>{{0.350, 0.275}}));
}

// ---------------------------------------------------------------------------
// 记分（V3 8.1.3 / 8.1.5）
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, ScoringSpec)
{
  // 8.1.3：塔基/中段/塔顶 在 L1 为 10/20/40，在 L2 为 20/40/80
  EXPECT_EQ(rules::SCORING.layer_points_l1, (std::array<int, 3>{{10, 20, 40}}));
  EXPECT_EQ(rules::SCORING.layer_points_l2, (std::array<int, 3>{{20, 40, 80}}));
  // 8.1.5：五色石放中央基座 250 分（附录 2 记分表同样写 250）
  EXPECT_EQ(rules::SCORING.stone_points, 250);
  // 8.1.1：TR 成功搬运每个 5 分
  EXPECT_EQ(rules::SCORING.transfer_points, 5);
  // 8.1.4：塔顶按**顶面颜色**归属；8.1.6：接触/顺序错不给分
  EXPECT_TRUE(rules::SCORING.top_scoring_by_face_color);
  EXPECT_TRUE(rules::SCORING.no_score_if_order_wrong);
  EXPECT_TRUE(rules::SCORING.no_score_if_in_contact_at_end);
}

// ---------------------------------------------------------------------------
// 机器人限制（V3 11.5/11.8）
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, RobotLimits)
{
  // 3.4.3 / 3.4.4
  EXPECT_EQ(rules::ROBOT.tr_max_items, 3);
  EXPECT_EQ(rules::ROBOT.br_max_items, 2);
  // 11.8：两台机器人总重不得超过 60 kg（V2 在 11.7，数值未变）
  EXPECT_NEAR(rules::ROBOT.two_robot_mass_kg, 60.0, 1e-12);
  EXPECT_NEAR(rules::ROBOT.br_max_height_m, 1.200, 1e-12);
}

// ---------------------------------------------------------------------------
// 条号表：V3 术语整体前移后的单一事实来源
// ---------------------------------------------------------------------------
TEST(RulesV3Snapshot, ClauseTableUsesV3TermNumbers)
{
  EXPECT_EQ(rules::CLAUSE.at("foundation"), "术语 10");
  EXPECT_EQ(rules::CLAUSE.at("middle"), "术语 11");
  EXPECT_EQ(rules::CLAUSE.at("top"), "术语 12");
  EXPECT_EQ(rules::CLAUSE.at("stone"), "术语 13");
  EXPECT_EQ(rules::CLAUSE.at("l1"), "术语 14");
  EXPECT_EQ(rules::CLAUSE.at("ramp_stairs"), "术语 15");
  EXPECT_EQ(rules::CLAUSE.at("l2"), "术语 16");
  EXPECT_EQ(rules::CLAUSE.at("stone_base"), "术语 7");
  // 从 传递区 起编号未变
  EXPECT_EQ(rules::CLAUSE.at("transfer_zone"), "术语 18");
  EXPECT_EQ(rules::CLAUSE.at("build_zone"), "术语 19");
  EXPECT_EQ(rules::CLAUSE.at("central_base"), "术语 20");
  EXPECT_EQ(rules::CLAUSE.at("whole_tower"), "术语 22");
}

TEST(RulesV3Snapshot, ClauseTableHasNoV2TermNumbers)
{
  // V2 的 术语 11/12/13/14 在 V3 里分别是 塔基/中段/塔顶/五色石 的**前一条**，
  // 继续引用会把"塔顶"指向"中段"。这里锁死四条与四条没问题的引用不混淆。
  EXPECT_EQ(rules::CLAUSE.at("foundation"), "术语 10");  // 不是 术语 11
  EXPECT_EQ(rules::CLAUSE.at("top"), "术语 12");         // 不是 术语 13
  EXPECT_EQ(rules::CLAUSE.at("stone"), "术语 13");       // 不是 术语 14
  // 8.1.5 的五色石分值，暗号：附录 2 记分表第 9 项
  EXPECT_EQ(rules::CLAUSE.at("scoring_stone"), "8.1.5");
}

TEST(RulesV3Snapshot, EverySpecCarriesItsV3Clause)
{
  // 每个道具规格都必须写着 V3 术语号，否则赛后无法追溯到原文。
  for (const rules::BlockSpec * spec : {&rules::FOUNDATION, &rules::MIDDLE, &rules::TOP}) {
    EXPECT_FALSE(spec->clause.empty()) << spec->name;
    EXPECT_EQ(spec->clause.rfind("术语 ", 0), 0U) << spec->name << " 的条号不是术语号";
  }
}
