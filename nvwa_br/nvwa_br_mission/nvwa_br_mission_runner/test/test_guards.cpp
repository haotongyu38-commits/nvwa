// 规则守卫。
//
// 这一组测试是整套任务层里最重要的一批：每条都对应一条会直接导致犯规或丢分的规则。
// 断言方式刻意用**原因码**而不是只断言 false —— 原因码是现场唯一能看到的东西，
// 只测"拒绝了"而不测"因为哪条拒绝"，等于允许以后换成任意理由拒绝。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/domain.hpp"
#include "nvwa_br_mission_runner/guards.hpp"

namespace nmr = nvwa::mission;

namespace
{
constexpr double kDuration = 180.0;

nmr::RobotView make_robot(nmr::RobotRole role, nmr::Zone zone, int carried = 0,
                          std::optional<nmr::ItemKind> kind = std::nullopt)
{
  nmr::RobotView r;
  r.role = role;
  r.zone = zone;
  r.carried = carried;
  r.carried_kind = kind;
  return r;
}

nmr::TowerSite make_site(int layers, bool verified = true, bool precise = true)
{
  nmr::TowerSite s;
  s.slot_id = "l1_public_1";
  s.zone = nmr::Zone::L1_PUBLIC;
  s.is_public = true;
  s.layers = layers;
  s.structurally_complete = layers == nmr::TOWER_LAYERS;
  s.alignment_verified = verified;
  s.alignment_precise = precise;
  return s;
}

struct Clocked
{
  std::shared_ptr<nmr::ManualClock> src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match{src, kDuration};

  Clocked()
  {
    match.start();
    src->advance(10.0);
  }
};

nmr::ActionBudget budget(double timeout = 5.0, double post = 1.0, double reserve = 2.0)
{
  nmr::ActionBudget b;
  b.timeout_s = timeout;
  b.post_check_window_s = post;
  b.end_reserve_s = reserve;
  return b;
}
}  // namespace

// ---------------------------------------------------------------------------
// 区域：TR 禁入 L1/L2
// ---------------------------------------------------------------------------
TEST(ZoneGuardTest, TrIsForbiddenFromL1AndL2)
{
  const nmr::RuleGuard guard(nmr::Team::RED);

  for (const auto zone : {nmr::Zone::L1_PRIVATE, nmr::Zone::L1_PUBLIC, nmr::Zone::L2}) {
    const auto d = guard.check_zone(nmr::RobotRole::TR, zone, 0);
    EXPECT_FALSE(d.allowed()) << "TR 在 " << nmr::to_string(zone) << " 应被拒";
    // 3.2.1 / 4.3.1：TR 严禁进入 L1/L2 任何位置。
    EXPECT_EQ(d.code(), "TR_ZONE_FORBIDDEN");
  }
}

TEST(ZoneGuardTest, TrIsAllowedOnGroundAndTransfer)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  for (const auto zone : {nmr::Zone::START, nmr::Zone::GROUND, nmr::Zone::STORAGE,
                          nmr::Zone::GROUND_PUBLIC_1, nmr::Zone::STONE_BASE,
                          nmr::Zone::RAMP, nmr::Zone::TRANSFER}) {
    EXPECT_TRUE(guard.check_zone(nmr::RobotRole::TR, zone, 0).allowed())
      << "TR 在 " << nmr::to_string(zone) << " 应被允许";
  }
}

TEST(ZoneGuardTest, BrCarryingInGroundIsForbidden)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 3.4.4：BR 在地面区不得携带任何比赛用品。
  const auto d = guard.check_zone(nmr::RobotRole::BR, nmr::Zone::GROUND, 1);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "BR_CARRY_IN_GROUND");

  // 空手在地面是允许的（3.2.2 允许 BR 在地面区运行）。
  EXPECT_TRUE(guard.check_zone(nmr::RobotRole::BR, nmr::Zone::GROUND, 0).allowed());
  // 携带在 L1/L2 是正常的（那正是它送货的地方）。
  EXPECT_TRUE(guard.check_zone(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 2).allowed());
}

// ---------------------------------------------------------------------------
// 携带上限
// ---------------------------------------------------------------------------
TEST(CarryGuardTest, LimitsMatchRuleSpec)
{
  const nmr::RuleGuard guard(nmr::Team::RED);

  EXPECT_TRUE(guard.check_carry(nmr::RobotRole::BR, 2, nmr::ItemKind::MIDDLE).allowed());
  EXPECT_FALSE(guard.check_carry(nmr::RobotRole::BR, 3, nmr::ItemKind::MIDDLE).allowed());
  EXPECT_EQ(guard.check_carry(nmr::RobotRole::BR, 3, nmr::ItemKind::MIDDLE).code(),
            "CARRY_LIMIT_EXCEEDED");

  EXPECT_TRUE(guard.check_carry(nmr::RobotRole::TR, 3, nmr::ItemKind::TOP).allowed());
  EXPECT_FALSE(guard.check_carry(nmr::RobotRole::TR, 4, nmr::ItemKind::TOP).allowed());
}

TEST(CarryGuardTest, NegativeCarryCountIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 负数是上游解析 bug。不能当 0 放行。
  const auto d = guard.check_carry(nmr::RobotRole::BR, -1, std::nullopt);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "CARRY_COUNT_INVALID");
}

TEST(CarryGuardTest, StoneCannotMixWithItems)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto d = guard.check_carry(nmr::RobotRole::TR, 2, nmr::ItemKind::STONE);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "STONE_MIXED_WITH_ITEMS");
}

TEST(CarryGuardTest, CarryingWithoutKnownKindIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 有件但型号未观测 -> 下游无法判层序。在放之前就拒，
  // 而不是等到放的时候才发现型号不对（那时机械臂已经动了）。
  const auto d = guard.check_carry(nmr::RobotRole::BR, 1, std::nullopt);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "CARRIED_KIND_UNKNOWN");
}

// ---------------------------------------------------------------------------
// 层序
// ---------------------------------------------------------------------------
TEST(LayerGuardTest, CorrectSequenceIsAllowed)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  EXPECT_TRUE(guard.check_layer_sequence(0, nmr::ItemKind::BASE, 0).allowed());
  EXPECT_TRUE(guard.check_layer_sequence(1, nmr::ItemKind::MIDDLE, 1).allowed());
  EXPECT_TRUE(guard.check_layer_sequence(2, nmr::ItemKind::TOP, 2).allowed());
}

TEST(LayerGuardTest, WrongKindAtLayerIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 3.5.2：顺序错 -> 8.1.6b 不得分。
  const auto d = guard.check_layer_sequence(0, nmr::ItemKind::TOP, 0);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "LAYER_ORDER_WRONG");

  EXPECT_EQ(guard.check_layer_sequence(1, nmr::ItemKind::BASE, 1).code(), "LAYER_ORDER_WRONG");
}

TEST(LayerGuardTest, TargetLayerMustMatchObservedCount)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 视觉看到已有 2 层，请求却放到第 0 层：事实与意图不一致。
  // 跳过或回退都是错的，必须拒。
  const auto d = guard.check_layer_sequence(2, nmr::ItemKind::BASE, 0);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "LAYER_FACT_MISMATCH");
}

TEST(LayerGuardTest, FullTowerRejectsFurtherLayers)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto d = guard.check_layer_sequence(3, nmr::ItemKind::TOP, 3);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "TOWER_FULL");
}

TEST(LayerGuardTest, InvalidLayerCountIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  EXPECT_EQ(guard.check_layer_sequence(-1, nmr::ItemKind::BASE, -1).code(), "LAYER_COUNT_INVALID");
  EXPECT_EQ(guard.check_layer_sequence(4, nmr::ItemKind::BASE, 4).code(), "LAYER_COUNT_INVALID");
}

// ---------------------------------------------------------------------------
// 建塔处包络（3.5.1）
// ---------------------------------------------------------------------------
TEST(ExtentGuardTest, WithinHalfEdgeIsAllowed)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // build_zone_edge_m = 0.500 -> 半径 0.250。
  EXPECT_TRUE(guard.check_build_zone_extent(0.0).allowed());
  EXPECT_TRUE(guard.check_build_zone_extent(0.200).allowed());
  // 正好 0.250 必须允许。拿整条 0.500 去比会让超限一倍的塔被判合格。
  EXPECT_TRUE(guard.check_build_zone_extent(0.250).allowed());
}

TEST(ExtentGuardTest, BeyondHalfEdgeIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto d = guard.check_build_zone_extent(0.300);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "EXTENT_EXCEEDED");

  // 0.500 = 整条边长。如果拿 0.500 当门限，这个值会被判合格 —— 而它其实已经
  // 顶到两个对角的边缘了。这条断言就是防止有人把半径/边长搞混。
  EXPECT_FALSE(guard.check_build_zone_extent(0.500).allowed());
}

TEST(ExtentGuardTest, NaNAndInfinityAreRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // NaN 与任何数比较都是 false，裸比较会把"未知"当"没超限"放行。
  const auto nan_d = guard.check_build_zone_extent(std::nan(""));
  EXPECT_FALSE(nan_d.allowed());
  EXPECT_EQ(nan_d.code(), "EXTENT_UNKNOWN");

  EXPECT_FALSE(guard.check_build_zone_extent(std::numeric_limits<double>::infinity()).allowed());
  EXPECT_FALSE(guard.check_build_zone_extent(-0.1).allowed());
}

// ---------------------------------------------------------------------------
// 叠塔前的对齐证据
// ---------------------------------------------------------------------------
TEST(AlignmentGuardTest, FirstLayerNeedsNoAlignment)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 0 层时没有下层可比，不该要求对齐证据。
  EXPECT_TRUE(guard.check_alignment_for_stacking(make_site(0, false, false)).allowed());
}

TEST(AlignmentGuardTest, VerifiedButImpreciseIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 这是 S0 引入 alignment_precise 的核心用途：
  // alignment_verified 可能只是 SlotOperator 的点云切片粗判。
  // 只查前者会在塔已经歪了的时候继续往上叠，把 90 mm 偏差叠成 180 mm。
  const auto d = guard.check_alignment_for_stacking(make_site(1, true, false));
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "ALIGNMENT_NOT_PRECISE");
}

TEST(AlignmentGuardTest, UnverifiedIsRejected)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto d = guard.check_alignment_for_stacking(make_site(2, false, false));
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "ALIGNMENT_NOT_VERIFIED");
}

TEST(AlignmentGuardTest, VerifiedAndPreciseIsAllowed)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  EXPECT_TRUE(guard.check_alignment_for_stacking(make_site(2, true, true)).allowed());
}

// ---------------------------------------------------------------------------
// 五色石资格（3.6.1）
// ---------------------------------------------------------------------------
TEST(StoneGuardTest, PickupRequiresProtection)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto robot = make_robot(nmr::RobotRole::TR, nmr::Zone::STONE_BASE, 0);

  const auto d = guard.check_stone_pickup(false, robot);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "PROTECTION_NOT_QUALIFIED");

  EXPECT_TRUE(guard.check_stone_pickup(true, robot).allowed());
}

TEST(StoneGuardTest, PickupOnlyByTr)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto br = make_robot(nmr::RobotRole::BR, nmr::Zone::STONE_BASE, 0);
  // 3.4.1：五色石由 TR 在地面第二公共区取出。
  const auto d = guard.check_stone_pickup(true, br);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "STONE_PICKUP_WRONG_ROBOT");
}

TEST(StoneGuardTest, PickupRequiresEmptyHands)
{
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto tr = make_robot(nmr::RobotRole::TR, nmr::Zone::STONE_BASE, 2, nmr::ItemKind::BASE);
  const auto d = guard.check_stone_pickup(true, tr);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "STONE_PICKUP_CARRY_NOT_EMPTY");
}

TEST(StoneGuardTest, PlaceRequiresBrWithExactlyOneStone)
{
  const nmr::RuleGuard guard(nmr::Team::RED);

  EXPECT_TRUE(guard
                .check_stone_place(nmr::RobotRole::BR, nmr::Zone::L2, 1, nmr::ItemKind::STONE)
                .allowed());

  // TR 不能放石。
  EXPECT_EQ(guard.check_stone_place(nmr::RobotRole::TR, nmr::Zone::L2, 1, nmr::ItemKind::STONE).code(),
            "STONE_PLACE_WRONG_ROBOT");
  // 位置不对。
  EXPECT_EQ(guard.check_stone_place(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 1,
                                    nmr::ItemKind::STONE).code(),
            "STONE_PLACE_WRONG_ZONE");
  // 手上不是那颗石：放下去的会是别的东西，比不做危险得多。
  EXPECT_EQ(guard.check_stone_place(nmr::RobotRole::BR, nmr::Zone::L2, 0, std::nullopt).code(),
            "STONE_NOT_HELD");
  EXPECT_EQ(guard.check_stone_place(nmr::RobotRole::BR, nmr::Zone::L2, 1, nmr::ItemKind::BASE).code(),
            "STONE_NOT_HELD");
}

// ---------------------------------------------------------------------------
// 时间
// ---------------------------------------------------------------------------
TEST(TimeGuardTest, ExpiredMatchIsRejected)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  c.src->advance(200.0);  // 超过 180

  const auto d = guard.check_time(c.match, budget());
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "MATCH_EXPIRED");
}

TEST(TimeGuardTest, InsufficientRemainingIsDistinctFromExpired)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);

  // 剩 9 秒，usable = 7。要 8 秒 -> 有比赛时间但来不及。
  c.src->advance(161.0);  // 10 + 161 = 171 -> remaining 9
  ASSERT_DOUBLE_EQ(c.match.remaining_s(), 9.0);

  const auto d = guard.check_time(c.match, budget(5.0, 1.0, 2.0));
  EXPECT_FALSE(d.allowed());
  // 原因码**必须**与 MATCH_EXPIRED 分开：前者走收尾，后者换更小的动作。
  // 恢复策略不同，合并成一个码会让行为树没法正确决策。
  EXPECT_EQ(d.code(), "NOT_ENOUGH_TIME");
}

TEST(TimeGuardTest, AffordableActionIsAllowed)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  EXPECT_TRUE(guard.check_time(c.match, budget(5.0, 1.0, 2.0)).allowed());
}

TEST(TimeGuardTest, NegativeBudgetIsRejected)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  nmr::ActionBudget bad;
  bad.timeout_s = -1.0;
  const auto d = guard.check_time(c.match, bad);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "BUDGET_INVALID");
}

TEST(TimeGuardTest, MatchOpenDistinguishesNotStarted)
{
  auto src = std::make_shared<nmr::ManualClock>(0.0);
  nmr::MatchClock match(src, kDuration);
  const nmr::RuleGuard guard(nmr::Team::RED);

  // 未开赛 = setup 阶段，不是错误状态，但比赛动作不该在这时执行。
  EXPECT_EQ(guard.check_match_open(match).code(), "MATCH_NOT_STARTED");

  match.start();
  EXPECT_TRUE(guard.check_match_open(match).allowed());

  src->advance(kDuration);
  EXPECT_EQ(guard.check_match_open(match).code(), "MATCH_EXPIRED");
}

// ---------------------------------------------------------------------------
// 保护法则闩锁
// ---------------------------------------------------------------------------
namespace
{
nmr::TowerSite red_full_tower(bool is_public)
{
  nmr::TowerSite s;
  s.slot_id = is_public ? "l1_public_1" : "l1_private_1";
  s.zone = is_public ? nmr::Zone::L1_PUBLIC : nmr::Zone::L1_PRIVATE;
  s.is_public = is_public;
  s.layers = 3;
  s.structurally_complete = true;
  s.top_face = nmr::TopFace::RED;
  return s;
}

nmr::TowerLayerTeams red_teams()
{
  nmr::TowerLayerTeams t;
  t.foundation = nmr::Team::RED;
  t.middle = nmr::Team::RED;
  return t;
}
}  // namespace

TEST(ProtectionLatchTest, NeedsTwoTowersAndOnePublic)
{
  nmr::ProtectionLatch latch;

  // 一座私有塔：不够。
  EXPECT_FALSE(latch.update({red_full_tower(false)}, {red_teams()}, nmr::Team::RED, true));
  EXPECT_EQ(latch.team_towers(), 1);
  EXPECT_EQ(latch.public_towers(), 0);

  // 两座私有塔：数量够但没有公共的，仍不算（3.6.1）。
  EXPECT_FALSE(latch.update({red_full_tower(false), red_full_tower(false)},
                            {red_teams(), red_teams()}, nmr::Team::RED, true));
  EXPECT_EQ(latch.team_towers(), 2);
  EXPECT_EQ(latch.public_towers(), 0);

  // 一私一公：满足。
  EXPECT_TRUE(latch.update({red_full_tower(false), red_full_tower(true)},
                           {red_teams(), red_teams()}, nmr::Team::RED, true));
  EXPECT_EQ(latch.public_towers(), 1);
}

TEST(ProtectionLatchTest, StaysQualifiedAfterTowerIsLost)
{
  nmr::ProtectionLatch latch;
  ASSERT_TRUE(latch.update({red_full_tower(false), red_full_tower(true)},
                           {red_teams(), red_teams()}, nmr::Team::RED, true));

  // 3.6.2：保护法则一旦满足即**永久**满足，即使塔随后被对手修改。
  // 这里模拟"塔被推倒"（列表清空），资格必须保持。
  EXPECT_TRUE(latch.update({}, {}, nmr::Team::RED, true));
  EXPECT_TRUE(latch.qualified());
}

TEST(ProtectionLatchTest, LatchStateIsReported)
{
  nmr::ProtectionLatch latch;
  ASSERT_TRUE(latch.update({red_full_tower(false), red_full_tower(true)},
                           {red_teams(), red_teams()}, nmr::Team::RED, true));
  // 刚满足时是由当前重算满足的，不是靠闩锁。
  EXPECT_FALSE(latch.satisfied_by_latch());

  latch.update({}, {}, nmr::Team::RED, true);
  // 现在是靠闩锁维持的 —— 调试窗口要能显示这一点，否则现场会困惑于
  // "塔都倒了为什么还允许取石"。
  EXPECT_TRUE(latch.satisfied_by_latch());
}

TEST(ProtectionLatchTest, MismatchedSitesAndTeamsNeverQualify)
{
  nmr::ProtectionLatch latch;
  // sites 与 teams 数量不匹配：**不做判定**，而不是跳过缺失项继续数。
  // 跳过会让"少给了一个颜色归属"静默变成"这座塔不算"，
  // 于是保护法则永远不满足，而现场看到的原因像是"塔没搭好"。
  EXPECT_FALSE(latch.update({red_full_tower(false), red_full_tower(true)}, {red_teams()},
                            nmr::Team::RED, true));
  EXPECT_FALSE(latch.qualified());
}

TEST(ProtectionLatchTest, StrictOwnColorCanBeRelaxed)
{
  // strict=true（3.6.1 说明框的严格口径）时，颜色未观测不算本队。
  nmr::ProtectionLatch strict_latch;
  nmr::TowerLayerTeams unknown;
  EXPECT_FALSE(strict_latch.update({red_full_tower(true), red_full_tower(true)},
                                   {unknown, unknown}, nmr::Team::RED, true));

  // strict=false（只按 3.5.7 看顶面与结构）时同一批塔算数。
  // 这个开关存在是因为两条规则口径不同，需要显式选择，而不是悄悄用错一条。
  nmr::ProtectionLatch relaxed_latch;
  EXPECT_TRUE(relaxed_latch.update({red_full_tower(true), red_full_tower(true)},
                                   {unknown, unknown}, nmr::Team::RED, false));
}

TEST(ProtectionLatchTest, EnemyTowerDoesNotCount)
{
  nmr::ProtectionLatch latch;
  nmr::TowerSite blue = red_full_tower(true);
  blue.top_face = nmr::TopFace::BLUE;
  EXPECT_FALSE(latch.update({blue, blue}, {red_teams(), red_teams()}, nmr::Team::RED, true));
}

TEST(ProtectionLatchTest, ResetClearsLatch)
{
  nmr::ProtectionLatch latch;
  ASSERT_TRUE(latch.update({red_full_tower(false), red_full_tower(true)},
                           {red_teams(), red_teams()}, nmr::Team::RED, true));
  latch.reset();
  EXPECT_FALSE(latch.qualified());
  EXPECT_EQ(latch.team_towers(), 0);
}

// ---------------------------------------------------------------------------
// 组合守卫 check_place_layer
// ---------------------------------------------------------------------------
TEST(PlaceLayerGuardTest, HappyPathIsAllowed)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto robot = make_robot(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 1, nmr::ItemKind::BASE);
  const auto site = make_site(0, false, false);

  EXPECT_TRUE(
    guard.check_place_layer(c.match, robot, site, nmr::ItemKind::BASE, 0, budget(), 0.100)
      .allowed());
}

TEST(PlaceLayerGuardTest, TimeIsCheckedBeforeCarrySoRootCauseWins)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  c.src->advance(200.0);  // 时间到

  // 同时"时间到"和"携带型号未知"。日志里先出现的必须是根因（时间到），
  // 而不是被后面的检查盖住。
  const auto robot = make_robot(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 1, std::nullopt);
  const auto d = guard.check_place_layer(c.match, robot, make_site(0, false, false),
                                         nmr::ItemKind::BASE, 0, budget(), 0.100);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "MATCH_EXPIRED");
}

TEST(PlaceLayerGuardTest, CarriedKindMustMatchRequestedLayer)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  // 手上是塔基，却请求放中段那一层。放下去就是层序错。
  const auto robot = make_robot(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 1, nmr::ItemKind::BASE);
  const auto d = guard.check_place_layer(c.match, robot, make_site(1), nmr::ItemKind::MIDDLE, 1,
                                         budget(), 0.100);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "CARRIED_KIND_MISMATCH");
}

TEST(PlaceLayerGuardTest, ImpreciseAlignmentBlocksThirdLayer)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto robot = make_robot(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 1, nmr::ItemKind::TOP);
  // 已有两层但只有粗判对齐：不许叠第三层。
  const auto d = guard.check_place_layer(c.match, robot, make_site(2, true, false),
                                         nmr::ItemKind::TOP, 2, budget(), 0.100);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "ALIGNMENT_NOT_PRECISE");
}

TEST(PlaceLayerGuardTest, ExtentIsCheckedLast)
{
  Clocked c;
  const nmr::RuleGuard guard(nmr::Team::RED);
  const auto robot = make_robot(nmr::RobotRole::BR, nmr::Zone::L1_PUBLIC, 1, nmr::ItemKind::BASE);
  const auto d =
    guard.check_place_layer(c.match, robot, make_site(0, false, false), nmr::ItemKind::BASE, 0,
                            budget(), 0.400);
  EXPECT_FALSE(d.allowed());
  EXPECT_EQ(d.code(), "EXTENT_EXCEEDED");
}
