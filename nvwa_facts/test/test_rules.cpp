// 规则对齐与契约测试：把"V3 到底规定了什么"变成可执行的断言。
//
// 这些测试的目的不是"跑通"，而是**防止回退**。每一条断言都对应一次真实的规则误读：
//
// * R1 把储存区/棋盘当 BR 的槽位（3.4.1 说那是 TR 的活）
// * R2 把塔顶初态当成"红顶/蓝顶"（4.1.4 说"某一侧面向上"）
// * R3 以为"1 座塔 + 五色石"合法（3.6.1 说保护法则是前置资格）
// * P0 层心距写成 0.350/0.350（第三层是 200 的塔顶，应是 0.275）
//
// 契约（三值逻辑 / 来源等级 / 视角门槛 / 残差置信度）也放在这里：它们同样是
// "规则的可执行化"——把"看不出准不准就不许说得肯定"写成编译期与运行期都能验的约束。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <regex>
#include <string>

#include "nvwa_facts/contracts.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"

namespace rules = nvwa::facts::rules;

using nvwa::facts::FitQuality;
using nvwa::facts::SourceLevel;
using nvwa::facts::TruthValue;
using nvwa::facts::ViewRequirement;

TEST(RulesTest, TowerLayerCenterSpacings)
{
  // 层心距必须是 (0.350, 0.275)。
  // 推导：第 0->1 层 (350+350)/2 = 350 mm；第 1->2 层 (350+200)/2 = **275 mm**。
  // 第二段若写成 0.350，每一座搭好的三层塔都会被判失败（残差 75 mm），
  // 而视觉会一直报"层没放到位"，操作手只能反复微调已经放好的塔顶。
  const std::array<double, 2> spacings = rules::TOWER.center_spacings_m();
  EXPECT_NEAR(spacings[0], 0.350, 1e-9);
  EXPECT_NEAR(spacings[1], 0.275, 1e-9);
  EXPECT_NE(spacings[1], spacings[0]) << "第二段中心距绝不能被写成与第一段相同";
}

TEST(RulesTest, TowerLayerCentersAccumulateFromBottom)
{
  // 三层总高 0.900 m（3.5.2 + 术语 22），各层中心高度按下缘累加折半。
  EXPECT_NEAR(rules::TOWER.total_height_m(), 0.900, 1e-9);
  EXPECT_NEAR(rules::TOWER.center_z(0), 0.175, 1e-9);
  EXPECT_NEAR(rules::TOWER.center_z(1), 0.525, 1e-9);
  // 第三层：下缘 0.700 + 200/2 = 0.800（不是"层号 x 350 + 100"的 0.875）。
  EXPECT_NEAR(rules::TOWER.center_z(2), 0.800, 1e-9);
  // L2 上的三层塔从 0.9 起算：中心依次 1.075 / 1.425 / 1.700。
  EXPECT_NEAR(rules::TOWER.center_z(0, 0.9), 1.075, 1e-9);
  EXPECT_NEAR(rules::TOWER.center_z(2, 0.9), 1.700, 1e-9);
  // 越界层号返回 NaN，让调用方的残差比较必然失败，而不是悄悄给出一个正常高度。
  EXPECT_TRUE(std::isnan(rules::TOWER.center_z(3)));
  EXPECT_TRUE(std::isnan(rules::TOWER.center_z(-1)));
}

TEST(RulesTest, BlockSpecsMatchClause)
{
  // 边长来自 V3 术语 10/11/12，球径来自术语 13（207~213 mm，中值 210）。
  EXPECT_NEAR(rules::FOUNDATION.max_edge_m(), 0.350, 1e-9);
  EXPECT_NEAR(rules::MIDDLE.max_edge_m(), 0.350, 1e-9);  // 术语 11：与塔基同规格
  EXPECT_NEAR(rules::TOP.max_edge_m(), 0.200, 1e-9);    // 术语 12
  // V3 术语 13 把五色石从「直径约 200」改成「207~213 mm」，中值 210。
  EXPECT_NEAR(rules::STONE_DIAMETER_M / 2.0, 0.105, 1e-9);
  EXPECT_EQ(rules::TOP.side_face_pattern, "MIXED");
  EXPECT_EQ(rules::FOUNDATION.side_face_pattern, "PURE");
  // 4.1.4：开赛时"某一侧面向上" -> 初态是 MIXED，不是 PURE_RED/PURE_BLUE。
  EXPECT_EQ(rules::TOP_ORIENTATION.initial_face_up, "MIXED");
  EXPECT_TRUE(rules::TOP_ORIENTATION.flip_allowed);      // 3.5.8
  EXPECT_TRUE(rules::TOP_ORIENTATION.sides_mixed);       // 术语 13
  EXPECT_TRUE(rules::TOP_ORIENTATION.opposite_faces_pure);
  EXPECT_NEAR(rules::TOP_ORIENTATION.flip_axis_deg, 90.0, 1e-9);
  // 中段与塔基同规格这一点是"视觉不猜层位"的根据：尺寸分不出层位。
  EXPECT_EQ(rules::FOUNDATION.edge_m, rules::MIDDLE.edge_m);
}

TEST(RulesTest, FieldHeightsDriveCameraVisibility)
{
  // 场高来自 V3 术语 14/16/20，并且它们能推出"头部相机看不到塔顶"这个结论。
  EXPECT_NEAR(rules::FIELD.l1_build_floor_z_m(), 0.600, 1e-9);
  EXPECT_NEAR(rules::FIELD.l2_build_floor_z_m(), 0.900, 1e-9);
  EXPECT_NEAR(rules::FIELD.central_base_rim_z_m(), 1.700, 1e-9);  // 0.9 + 0.8
  const double tower_top_on_l1 = rules::FIELD.l1_build_floor_z_m() + rules::TOWER.total_height_m();
  EXPECT_NEAR(tower_top_on_l1, 1.500, 1e-9);
  // BR 限高 1.2 m（11.6）-> L1 上的三层塔顶面在车体高度之上，头部相机必然在目标下方。
  EXPECT_GT(tower_top_on_l1, rules::ROBOT.br_max_height_m);
  EXPECT_NEAR(rules::FIELD.tower_top_z_on_l2_m(), 1.800, 1e-9);
  // 座孔与外沿：球半径 0.105 > 孔半径 0.090 -> 球不会穿孔，只坐在孔口。
  EXPECT_NEAR(rules::FIELD.central_base_hole_radius_m(), 0.090, 1e-9);
  EXPECT_NEAR(rules::FIELD.central_base_rim_annulus_outer_radius_m(), 0.135, 1e-9);
  EXPECT_GT(rules::STONE_DIAMETER_M / 2.0, rules::FIELD.central_base_hole_radius_m());
}

TEST(RulesTest, ProtectionGatesTheStone)
{
  // 3.6.1：保护法则是取五色石的**资格**，不是可选加分项。
  // 因此"1 座塔 + 五色石"在规则上不成立。这里只固定规则数值。
  EXPECT_EQ(rules::PROTECTION.towers_required, 2);
  EXPECT_EQ(rules::PROTECTION.public_required, 1);
  EXPECT_TRUE(rules::PROTECTION.strict_own_color);
  EXPECT_TRUE(rules::PROTECTION.permanent_once_qualified);  // 3.6.2：一旦满足永久满足
  EXPECT_EQ(rules::SCORING.stone_points, 250);              // 8.1.5
  EXPECT_GT(rules::SCORING.stone_points, rules::SCORING.tower_points("L1"));
}

TEST(RulesTest, BrCannotCarryOnGround)
{
  // 3.4.4：BR 在 L1/L2 最多 2 件，地面区一件都不能带 -> 决定"两趟一塔"。
  EXPECT_EQ(rules::ROBOT.br_max_items, 2);
  EXPECT_EQ(rules::ROBOT.tr_max_items, 3);  // 3.4.3
  EXPECT_NEAR(rules::ROBOT.br_max_height_m, 1.200, 1e-9);
  // V3 11.8：两台机器人总重不得超过 60 kg（V2 是 11.7，数值未变）。
  EXPECT_NEAR(rules::ROBOT.two_robot_mass_kg, 60.0, 1e-9);
}

TEST(RulesTest, ScoringTowerPointsPerLevel)
{
  // 8.1.3：L1 三层 10/20/40，L2 翻倍 20/40/80。
  EXPECT_EQ(rules::SCORING.tower_points("L1"), 70);
  EXPECT_EQ(rules::SCORING.tower_points("L2"), 140);
  // 大小写不敏感：拼成 "l2" 不能静默拿到 L1 的分值表（否则节拍账直接少算一半）。
  EXPECT_EQ(rules::SCORING.tower_points("l2"), 140);
  EXPECT_EQ(rules::SCORING.tower_points(""), 70);
}

TEST(RulesTest, ForbiddenRegionsAreDeclared)
{
  // R1：储存区、5x5 棋盘、石基座被显式列为"不属于 BR 职责"，并附条号。
  EXPECT_NE(rules::BR_FORBIDDEN_REGIONS.count("storage"), 0U);
  EXPECT_NE(rules::BR_FORBIDDEN_REGIONS.count("ground_board_5x5"), 0U);
  EXPECT_NE(rules::BR_FORBIDDEN_REGIONS.count("stone_base"), 0U);
  // 每个禁止区域的理由都必须引用规则条号（形如 "3.4.1"），否则赛后无法追溯依据。
  const std::regex clause(R"(\d+\.\d+)");
  for (const auto & entry : rules::BR_FORBIDDEN_REGIONS) {
    EXPECT_TRUE(std::regex_search(entry.second, clause)) << entry.first << " 的理由缺条号";
  }
  // BR 允许观测的区域只有四类，且与禁止区域不相交。
  EXPECT_EQ(rules::BR_OBSERVATION_REGIONS.size(), 4U);
  for (const std::string & region : rules::BR_OBSERVATION_REGIONS) {
    EXPECT_EQ(rules::BR_FORBIDDEN_REGIONS.count(region), 0U) << region << " 不该同时被允许与禁止";
  }
}

TEST(RulesTest, ClauseTableCarriesEveryRuleNumber)
{
  // 条号表的 key 与算子/事件引用的一一对应；缺 key 会在 at() 处抛异常。
  EXPECT_EQ(rules::CLAUSE.at("tower_order"), "3.5.2");
  EXPECT_EQ(rules::CLAUSE.at("top_initial_pose"), "4.1.4");
  EXPECT_EQ(rules::CLAUSE.at("br_capacity"), "3.4.4");
  EXPECT_EQ(rules::CLAUSE.at("protection"), "术语 23 / 3.6.1");
  // V3 因删去原 2.4 而把术语编号整体前移，这几条是关键（老代码引用的 11/12/13/14 已失效）。
  EXPECT_EQ(rules::CLAUSE.at("foundation"), "术语 10");
  EXPECT_EQ(rules::CLAUSE.at("middle"), "术语 11");
  EXPECT_EQ(rules::CLAUSE.at("top"), "术语 12");
  EXPECT_EQ(rules::CLAUSE.at("stone"), "术语 13");
  EXPECT_EQ(rules::CLAUSE.at("stone_base"), "术语 7");
  // V3 3.6.4 新增「抢夺僵持」，原 3.6.4（放置五色石）后移为 3.6.5。
  EXPECT_EQ(rules::CLAUSE.at("stone_flow"), "3.6.3 / 3.6.5");
  EXPECT_EQ(rules::CLAUSE.at("tower_footprint"), "3.5.1");
  EXPECT_GE(rules::CLAUSE.size(), 30U);
}

// ---------------------------------------------------------------------------
// 契约：三值逻辑 / 来源等级 / 视角门槛 / 残差置信度
// ---------------------------------------------------------------------------
TEST(ContractsTest, TruthValueKeepsThreeDistinctStates)
{
  // 三值是三个**互不相同**的值。UNKNOWN 不是 FALSE，也不是 TRUE。
  EXPECT_NE(TruthValue::UNKNOWN, TruthValue::FALSE);
  EXPECT_NE(TruthValue::UNKNOWN, TruthValue::TRUE);
  EXPECT_EQ(nvwa::facts::to_string(TruthValue::UNKNOWN), "UNKNOWN");
  EXPECT_EQ(nvwa::facts::to_string(TruthValue::TRUE), "TRUE");
  EXPECT_EQ(nvwa::facts::to_string(TruthValue::FALSE), "FALSE");
  // 注意：`if (value)` 与 to_bool(value) 都在编译期被禁止（enum class + 删除函数），
  // 这条约束无法在运行期断言，只能靠头文件里的删除声明守住。
}

TEST(ContractsTest, SourceLevelGatesUsages)
{
  // 只有 L0 允许精放；抓取允许到 L1；L2/L3 只能"走近看看"。
  EXPECT_TRUE(nvwa::facts::allows_precise_placement(SourceLevel::L0_ROI_3D));
  EXPECT_FALSE(nvwa::facts::allows_precise_placement(SourceLevel::L1_2D_DEPTH));
  EXPECT_TRUE(nvwa::facts::allows_grasp(SourceLevel::L0_ROI_3D));
  EXPECT_TRUE(nvwa::facts::allows_grasp(SourceLevel::L1_2D_DEPTH));
  EXPECT_FALSE(nvwa::facts::allows_grasp(SourceLevel::L2_SINGLE_3D));
  EXPECT_FALSE(nvwa::facts::allows_grasp(SourceLevel::L3_PRIOR));
  // 标签进日志与终端面板，必须稳定。
  EXPECT_EQ(nvwa::facts::label(SourceLevel::L0_ROI_3D), "L0/ROI-3D");
  EXPECT_EQ(nvwa::facts::label(SourceLevel::L3_PRIOR), "L3/prior");
  // IntEnum 数值必须与 Python 版一致：它们会被写进消息字段。
  EXPECT_EQ(static_cast<int>(SourceLevel::L0_ROI_3D), 0);
  EXPECT_EQ(static_cast<int>(SourceLevel::L3_PRIOR), 3);
}

TEST(ContractsTest, ViewRequirementRefusesUnmeasuredAngle)
{
  ViewRequirement requirement;
  requirement.name = "box";
  requirement.max_view_angle_deg = 60.0;
  requirement.min_pixels = 100;
  // 上游没测出视角（相机外参未就绪 / TF 断了）：一律 UNKNOWN，不能默认"应该没问题"。
  EXPECT_EQ(requirement.observable(std::nullopt), TruthValue::UNKNOWN);
  // NaN 也必须按"没测出"处理：NaN 与任何数比较都是 false，不特判会让所有门限被跳过。
  EXPECT_EQ(requirement.observable(std::numeric_limits<double>::quiet_NaN()), TruthValue::UNKNOWN);
  EXPECT_EQ(requirement.observable(30.0, 100), TruthValue::TRUE);
  EXPECT_EQ(requirement.observable(70.0, 100), TruthValue::UNKNOWN);  // 太斜
  EXPECT_EQ(requirement.observable(30.0, 99), TruthValue::UNKNOWN);   // 像素不够
}

TEST(ContractsTest, ViewRequirementHonoursAngleFloor)
{
  // 塔顶六面分类要求"斜视"：太正（近垂直俯视）时只看得见朝上的那一面，
  // 判不出"翻哪一侧"，属于视角不成立。下限必须真的生效。
  ViewRequirement requirement;
  requirement.name = "top";
  requirement.max_view_angle_deg = 55.0;
  requirement.min_view_angle_deg = 25.0;
  EXPECT_EQ(requirement.observable(10.0), TruthValue::UNKNOWN);
  EXPECT_EQ(requirement.observable(25.0), TruthValue::TRUE);
  EXPECT_EQ(requirement.observable(55.0), TruthValue::TRUE);
  EXPECT_EQ(requirement.observable(56.0), TruthValue::UNKNOWN);
}

TEST(ContractsTest, ViewRequirementEstimatesPixelsAtDistance)
{
  ViewRequirement requirement;
  // 447 px * 0.35 m / 1.0 m = 156 px
  EXPECT_EQ(requirement.min_pixels_at(1.0, 447.0, 0.35), 156);
  // 距离退化（TF 未就绪常给 0）时返回"足够大"，而不是除零后转 int 的未定义行为。
  EXPECT_EQ(requirement.min_pixels_at(0.0, 447.0, 0.35), 1000000000);
}

TEST(ContractsTest, FitQualityDerivesConfidenceFromResidual)
{
  // conf = exp(-(r/r0)^2)：三个特征点都有物理含义。
  const FitQuality perfect = FitQuality::from_residual(0.0, 0.005);
  EXPECT_NEAR(perfect.confidence, 1.0, 1e-12);
  EXPECT_EQ(perfect.accepted(), TruthValue::TRUE);

  const FitQuality at_limit = FitQuality::from_residual(0.005, 0.005);
  EXPECT_NEAR(at_limit.confidence, std::exp(-1.0), 1e-12);  // 0.368：刚够
  EXPECT_EQ(at_limit.accepted(), TruthValue::TRUE);

  const FitQuality over = FitQuality::from_residual(0.020, 0.005);
  EXPECT_NEAR(over.confidence, std::exp(-16.0), 1e-9);  // 1.1e-7：等于没有
  // 残差超限是**事实坏掉**（FALSE），不是"不知道"（UNKNOWN）。
  EXPECT_EQ(over.accepted(), TruthValue::FALSE);
}

TEST(ContractsTest, FitQualityDowngradeZeroesConfidence)
{
  FitQuality quality = FitQuality::from_residual(0.001, 0.005);
  const double before = quality.confidence;
  EXPECT_GT(before, 0.9);

  // TTL 过期 / TF 不可用 -> 降到 L3 并清零置信度。
  const FitQuality stale = quality.downgrade(SourceLevel::L3_PRIOR);
  EXPECT_EQ(stale.source_level, SourceLevel::L3_PRIOR);
  EXPECT_DOUBLE_EQ(stale.confidence, 0.0);
  EXPECT_DOUBLE_EQ(stale.residual, quality.residual) << "降级不该篡改残差本身";
  // 只改 state 不改等级，会让消费者以为"刚用 ROI 拟合出来"，于是拿去做精放。

  // 传入比当前更好的等级时不奖励，也不该把一条本来可信的事实打成 0 置信。
  const FitQuality unchanged = quality.downgrade(SourceLevel::L0_ROI_3D);
  EXPECT_EQ(unchanged.source_level, SourceLevel::L0_ROI_3D);
  EXPECT_DOUBLE_EQ(unchanged.confidence, before);
}
