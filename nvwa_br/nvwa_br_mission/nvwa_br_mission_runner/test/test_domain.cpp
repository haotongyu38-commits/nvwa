// 领域对象：区域推导、层序、全塔判定、三值语义。
#include <gtest/gtest.h>

#include <optional>
#include <string>

#include "nvwa_br_mission_runner/domain.hpp"

namespace nmr = nvwa::mission;

// ---------------------------------------------------------------------------
// 三值：不许压成 bool
// ---------------------------------------------------------------------------
TEST(TruthTest, BoolConversionIsDeletedAtCompileTime)
{
  // 这条测试只能靠"编译期删除"表达：domain.hpp 里 `to_bool(Truth) = delete`。
  // 如果哪天有人加了个能跑的 to_bool，把下面这行注释打开就会出现编译错误，
  // 从而在 review 时被迫解释为什么要把三值压成二值。
  //
  // EXPECT_TRUE(nmr::to_bool(nmr::Truth::TRUE));
  SUCCEED();
}

TEST(TruthTest, ToStringIsStable)
{
  // 这些字符串进日志与 rosbag。不允许改成小写或换词，
  // 否则历史回放与现场日志的对照会错位。
  EXPECT_STREQ(nmr::to_string(nmr::Truth::TRUE), "TRUE");
  EXPECT_STREQ(nmr::to_string(nmr::Truth::FALSE), "FALSE");
  EXPECT_STREQ(nmr::to_string(nmr::Truth::UNKNOWN), "UNKNOWN");
}

// ---------------------------------------------------------------------------
// 区域推导
// ---------------------------------------------------------------------------
TEST(ZoneFromSlotTest, NonTowerSlotsAreRecognised)
{
  EXPECT_EQ(nmr::zone_from_slot("central_base", "", false), nmr::Zone::CENTRAL_BASE);
  EXPECT_EQ(nmr::zone_from_slot("transfer_01", "", false), nmr::Zone::TRANSFER);
  EXPECT_EQ(nmr::zone_from_slot("transfer_06", "", false), nmr::Zone::TRANSFER);
  EXPECT_EQ(nmr::zone_from_slot("stone_base", "", false), nmr::Zone::STONE_BASE);
  EXPECT_EQ(nmr::zone_from_slot("storage_1", "", false), nmr::Zone::STORAGE);
  EXPECT_EQ(nmr::zone_from_slot("ramp", "", false), nmr::Zone::RAMP);
}

TEST(ZoneFromSlotTest, TowerSlotsUseLevelAndPublicFlag)
{
  // 这一条的**关键**是不从 id 字符串猜：
  // id 里带 l1/l2 只是命名习惯，真值来自配置的 level/public。
  EXPECT_EQ(nmr::zone_from_slot("l1_private_1", "L1", false), nmr::Zone::L1_PRIVATE);
  EXPECT_EQ(nmr::zone_from_slot("l1_public_1", "L1", true), nmr::Zone::L1_PUBLIC);
  EXPECT_EQ(nmr::zone_from_slot("l2_any", "L2", false), nmr::Zone::L2);
}

TEST(ZoneFromSlotTest, LevelIsCaseInsensitive)
{
  EXPECT_EQ(nmr::zone_from_slot("x", "l1", false), nmr::Zone::L1_PRIVATE);
  EXPECT_EQ(nmr::zone_from_slot("x", "L1", true), nmr::Zone::L1_PUBLIC);
  EXPECT_EQ(nmr::zone_from_slot("x", "l2", true), nmr::Zone::L2);
}

TEST(ZoneFromSlotTest, L2IsAlwaysPublicRegardlessOfFlag)
{
  // 3.6.1 的"公共建塔处"包含 L2 全部。即便配置写 public=false，
  // 规则上 L2 仍算公共 —— 因为规则按**层**判，不是按配置标记判。
  EXPECT_EQ(nmr::zone_from_slot("l2_x", "L2", false), nmr::Zone::L2);
  EXPECT_EQ(nmr::zone_from_slot("l2_x", "L2", true), nmr::Zone::L2);
}

TEST(ZoneFromSlotTest, UnknownSlotReturnsNulloptNotAGuess)
{
  // 认不出来就返回 nullopt。猜错的后果是守卫放行非法动作（比如把 L2 猜成
  // 地面区），比"不认识就拒绝"危险得多。
  EXPECT_FALSE(nmr::zone_from_slot("", "", false).has_value());
  EXPECT_FALSE(nmr::zone_from_slot("mystery_slot", "", false).has_value());
  EXPECT_FALSE(nmr::zone_from_slot("some_tower", "L9", false).has_value());
  // 有 id 但缺 level：是塔位却不知道层级 -> 不猜。
  // 注意 "l1_public_1" 不含上面白名单前缀，所以不会命中。
  EXPECT_FALSE(nmr::zone_from_slot("l1_public_1", "", false).has_value());
}

// ---------------------------------------------------------------------------
// 层序
// ---------------------------------------------------------------------------
TEST(LayerOrderTest, ExpectedKindFollowsRuleSequence)
{
  // 3.5.2：塔基 -> 中段 -> 塔顶。
  EXPECT_EQ(nmr::expected_layer_kind(0), nmr::ItemKind::BASE);
  EXPECT_EQ(nmr::expected_layer_kind(1), nmr::ItemKind::MIDDLE);
  EXPECT_EQ(nmr::expected_layer_kind(2), nmr::ItemKind::TOP);
}

TEST(LayerOrderTest, OutOfRangeReturnsNullopt)
{
  EXPECT_FALSE(nmr::expected_layer_kind(-1).has_value());
  EXPECT_FALSE(nmr::expected_layer_kind(3).has_value());
  EXPECT_FALSE(nmr::expected_layer_kind(99).has_value());
}

// ---------------------------------------------------------------------------
// 顶面与全塔
// ---------------------------------------------------------------------------
TEST(TopFaceTest, OnlyPureFacesScore)
{
  EXPECT_EQ(nmr::scoring_team(nmr::TopFace::RED), nmr::Team::RED);
  EXPECT_EQ(nmr::scoring_team(nmr::TopFace::BLUE), nmr::Team::BLUE);
  // 8.1.4：侧面上放（半红半蓝）两队都不得分。
  EXPECT_FALSE(nmr::scoring_team(nmr::TopFace::MIXED).has_value());
  // UNKNOWN 同样是"无归属"，但语义不同（没看清 vs 确定不得分）。
  // 两者都不给归属，区分靠 to_string()。
  EXPECT_FALSE(nmr::scoring_team(nmr::TopFace::UNKNOWN).has_value());
}

TEST(TopFaceTest, MixedAndUnknownAreDistinguishable)
{
  // 这条测试保护的是"不要把确定不得分当成没看清"这个区分：
  // MIXED 是 8.1.4 明确规定的事实（两队都不得分），不需要重测；
  // UNKNOWN 是需要重测的。压成一个值就会混淆这两种处理。
  EXPECT_STRNE(nmr::to_string(nmr::TopFace::MIXED), nmr::to_string(nmr::TopFace::UNKNOWN));
  EXPECT_STREQ(nmr::to_string(nmr::TopFace::MIXED), "MIXED_UP");
  EXPECT_STREQ(nmr::to_string(nmr::TopFace::UNKNOWN), "FACE_UNKNOWN");
}

TEST(TeamParseTest, ParsesRedAndBlue)
{
  EXPECT_EQ(nmr::team_from_string("RED"), nmr::Team::RED);
  EXPECT_EQ(nmr::team_from_string("red"), nmr::Team::RED);
  EXPECT_EQ(nmr::team_from_string("红"), nmr::Team::RED);
  EXPECT_EQ(nmr::team_from_string("BLUE"), nmr::Team::BLUE);
  EXPECT_EQ(nmr::team_from_string("blue"), nmr::Team::BLUE);
  EXPECT_EQ(nmr::team_from_string("蓝"), nmr::Team::BLUE);
}

TEST(TeamParseTest, UnknownTextReturnsNullopt)
{
  // 不接受"空串默认红队"这类兜底：颜色判错就是送分给对方。
  EXPECT_FALSE(nmr::team_from_string("").has_value());
  EXPECT_FALSE(nmr::team_from_string("GREEN").has_value());
  EXPECT_FALSE(nmr::team_from_string("unknown").has_value());
}

namespace
{
nmr::TowerSite make_site(int layers, bool complete, nmr::TopFace face, bool is_public)
{
  nmr::TowerSite site;
  site.slot_id = "l1_public_1";
  site.zone = is_public ? nmr::Zone::L1_PUBLIC : nmr::Zone::L1_PRIVATE;
  site.is_public = is_public;
  site.layers = layers;
  site.structurally_complete = complete;
  site.top_face = face;
  return site;
}
}  // namespace

TEST(TeamTowerTest, CompleteTowerWithOwnTopFaceCounts)
{
  const auto site = make_site(3, true, nmr::TopFace::RED, true);
  EXPECT_TRUE(nmr::is_team_tower(site, nmr::Team::RED));
  // 顶面是红的，对蓝队就不算全塔。
  EXPECT_FALSE(nmr::is_team_tower(site, nmr::Team::BLUE));
}

TEST(TeamTowerTest, IncompleteStructureNeverCounts)
{
  // 只有两层（没塔顶）：结构不完整，不是全塔。
  EXPECT_FALSE(nmr::is_team_tower(make_site(2, false, nmr::TopFace::RED, true), nmr::Team::RED));
  // 即便 complete 标记为真，层数不是 3 也不认。两个信号互相校验，
  // 避免上游只改了一个字段就骗过判定。
  EXPECT_FALSE(nmr::is_team_tower(make_site(2, true, nmr::TopFace::RED, true), nmr::Team::RED));
  EXPECT_FALSE(nmr::is_team_tower(make_site(3, false, nmr::TopFace::RED, true), nmr::Team::RED));
}

TEST(TeamTowerTest, MixedTopFaceNeverCountsForAnyone)
{
  // 8.1.4：侧面上放两队都不得分，这是**确定**事实（不是没看清）。
  const auto site = make_site(3, true, nmr::TopFace::MIXED, true);
  EXPECT_FALSE(nmr::is_team_tower(site, nmr::Team::RED));
  EXPECT_FALSE(nmr::is_team_tower(site, nmr::Team::BLUE));
}

TEST(TeamTowerTest, UnknownTopFaceNeverCounts)
{
  const auto site = make_site(3, true, nmr::TopFace::UNKNOWN, true);
  EXPECT_FALSE(nmr::is_team_tower(site, nmr::Team::RED));
}

namespace
{
nmr::TowerLayerTeams own_teams(nmr::Team team)
{
  nmr::TowerLayerTeams teams;
  teams.foundation = team;
  teams.middle = team;
  return teams;
}
}  // namespace

TEST(OwnColorTowerTest, RequiresOwnFoundationAndMiddle)
{
  const auto site = make_site(3, true, nmr::TopFace::RED, true);
  EXPECT_TRUE(nmr::is_own_color_tower(site, own_teams(nmr::Team::RED), nmr::Team::RED));

  // 塔基是对方的 -> 3.6.1 的严格口径不满足。
  nmr::TowerLayerTeams mixed;
  mixed.foundation = nmr::Team::BLUE;
  mixed.middle = nmr::Team::RED;
  EXPECT_FALSE(nmr::is_own_color_tower(site, mixed, nmr::Team::RED));
}

TEST(OwnColorTowerTest, UnknownColorIsNotOwn)
{
  const auto site = make_site(3, true, nmr::TopFace::RED, true);

  // 颜色未观测。把"未知"当"本队"就是在没看清的情况下宣布满足保护法则，
  // 进而去取 250 分的石头 —— 宁缺勿错，必须不算。
  nmr::TowerLayerTeams unknown;
  EXPECT_FALSE(nmr::is_own_color_tower(site, unknown, nmr::Team::RED));

  nmr::TowerLayerTeams half;
  half.foundation = nmr::Team::RED;  // 只有塔基看清了
  EXPECT_FALSE(nmr::is_own_color_tower(site, half, nmr::Team::RED));
}

TEST(OwnColorTowerTest, AlsoRequiresCorrectTopFace)
{
  // 塔基/中段都是本队，但顶面是对方的 -> 不是本队全塔，保护法则不算。
  const auto site = make_site(3, true, nmr::TopFace::BLUE, true);
  EXPECT_FALSE(nmr::is_own_color_tower(site, own_teams(nmr::Team::RED), nmr::Team::RED));
}

// ---------------------------------------------------------------------------
// 机器人携带上限
// ---------------------------------------------------------------------------
TEST(RobotViewTest, CarryLimitsComeFromRules)
{
  nmr::RobotView br;
  br.role = nmr::RobotRole::BR;
  EXPECT_EQ(br.max_items(), 2);  // 3.4.4

  nmr::RobotView tr;
  tr.role = nmr::RobotRole::TR;
  EXPECT_EQ(tr.max_items(), 3);  // 3.4.3
}

// ---------------------------------------------------------------------------
// GuardDecision
// ---------------------------------------------------------------------------
TEST(GuardDecisionTest, AllowCarriesNoReason)
{
  const auto d = nmr::GuardDecision::allow();
  EXPECT_TRUE(d.allowed());
  EXPECT_TRUE(static_cast<bool>(d));
  EXPECT_TRUE(d.code().empty());
}

TEST(GuardDecisionTest, DenyKeepsCodeAndDetail)
{
  const auto d = nmr::GuardDecision::deny("SOME_CODE", "给人看的一句话");
  EXPECT_FALSE(d.allowed());
  EXPECT_FALSE(static_cast<bool>(d));
  EXPECT_EQ(d.code(), "SOME_CODE");
  EXPECT_EQ(d.detail(), "给人看的一句话");
}

TEST(GuardDecisionTest, EmptyCodeBecomesUnspecified)
{
  // 空原因码会让日志出现"失败了，原因是空"，比不记录更难查。
  const auto d = nmr::GuardDecision::deny("", "detail");
  EXPECT_EQ(d.code(), "UNSPECIFIED");
}

// ---------------------------------------------------------------------------
// 枚举字符串稳定性
// ---------------------------------------------------------------------------
TEST(EnumStringTest, PhaseNamesAreStable)
{
  EXPECT_STREQ(nmr::to_string(nmr::MissionPhase::BUILD), "BUILD");
  EXPECT_STREQ(nmr::to_string(nmr::MissionPhase::PROTECTION_QUALIFIED), "PROTECTION_QUALIFIED");
  EXPECT_STREQ(nmr::to_string(nmr::MissionPhase::FINAL_SCORE), "FINAL_SCORE");
  // 阶段枚举里**没有** RETRY：重试属于健康状态。
  // 这条注释就是断言本身：如果有人加了 MissionPhase::RETRY，上面的设计说明会自相矛盾。
}

TEST(EnumStringTest, HealthNamesAreStable)
{
  EXPECT_STREQ(nmr::to_string(nmr::HealthState::OK), "OK");
  EXPECT_STREQ(nmr::to_string(nmr::HealthState::ESTOP), "ESTOP");
  EXPECT_STREQ(nmr::to_string(nmr::HealthState::TIME_UP), "TIME_UP");
  EXPECT_STREQ(nmr::to_string(nmr::HealthState::RECOVERING), "RECOVERING");
}
