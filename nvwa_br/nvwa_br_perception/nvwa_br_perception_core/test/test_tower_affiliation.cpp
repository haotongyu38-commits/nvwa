// M5：敌我塔归属测试。
//
// 覆盖清单验收用例：
// 1. 塔基蓝 + 塔顶纯红：foundation_team=BLUE、scoring_team=RED（不能把两者并成一个字段）；
// 2. 塔基红 + 塔顶蓝：scoring_team 由顶面决定，与塔基色无关；
// 3. 混色顶面：scoring_team=UNKNOWN（不拿塔基色补）；
// 4. 结构不完整：scoring_team=UNKNOWN；
// 5. 对手判定：is_opponent_base 与 is_opponent_scoring 是两个独立事实。
#include <gtest/gtest.h>

#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/tower_affiliation.hpp"

namespace
{
using nvwa::facts::TeamColor;
using nvwa::facts::TowerAffiliation;
using nvwa::facts::TowerObservation;
using nvwa::facts::UpFace;
using nvwa::perception::derive_affiliation;

TowerObservation tower(
  TeamColor foundation, TeamColor middle, UpFace top_face, bool complete)
{
  TowerObservation obs;
  obs.slot.id = "l1_public_1";
  obs.state = complete ? nvwa::facts::TowerState::COMPLETE
                       : nvwa::facts::TowerState::STACK_READY;
  obs.foundation_team = foundation;
  obs.middle_team = middle;
  obs.top_face = top_face;
  obs.structurally_complete = complete;
  obs.confidence = 0.9;
  return obs;
}

class TowerAffiliationTest : public ::testing::Test
{
};

TEST_F(TowerAffiliationTest, BlueFoundationRedTopScoresRed)
{
  const TowerObservation obs =
    tower(TeamColor::BLUE, TeamColor::BLUE, UpFace::PURE_RED, true);
  const TowerAffiliation result = derive_affiliation(obs, TeamColor::BLUE);
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.foundation_team, TeamColor::BLUE);
  EXPECT_EQ(result.middle_team, TeamColor::BLUE);
  EXPECT_EQ(result.top_face_team, TeamColor::RED);
  EXPECT_EQ(result.scoring_team, TeamColor::RED);  // 不是 BLUE
  // 塔基对手色、但当前得分是本队？我们按对手=BLUE 视角：蓝塔基是对手？不对——
  // 这里 our_team=BLUE，蓝塔基是本队、红顶是对手得分。
  EXPECT_FALSE(result.is_opponent_base);
  EXPECT_TRUE(result.is_opponent_scoring);
}

TEST_F(TowerAffiliationTest, RedFoundationBlueTopScoresBlue)
{
  const TowerObservation obs =
    tower(TeamColor::RED, TeamColor::RED, UpFace::PURE_BLUE, true);
  const TowerAffiliation result = derive_affiliation(obs, TeamColor::RED);
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.foundation_team, TeamColor::RED);
  EXPECT_EQ(result.scoring_team, TeamColor::BLUE);
  EXPECT_FALSE(result.is_opponent_base);
  EXPECT_TRUE(result.is_opponent_scoring);  // 对 RED 队而言，蓝顶是对方得分
}

TEST_F(TowerAffiliationTest, MixedTopKeepsScoringUnknown)
{
  const TowerObservation obs =
    tower(TeamColor::BLUE, TeamColor::BLUE, UpFace::MIXED, true);
  const TowerAffiliation result = derive_affiliation(obs, TeamColor::RED);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "TOP_FACE_UNKNOWN");
  EXPECT_EQ(result.scoring_team, TeamColor::UNKNOWN);  // 不是 BLUE
  EXPECT_EQ(result.top_face_team, TeamColor::UNKNOWN);
}

TEST_F(TowerAffiliationTest, IncompleteTowerKeepsScoringUnknown)
{
  const TowerObservation obs =
    tower(TeamColor::BLUE, TeamColor::BLUE, UpFace::PURE_RED, /*complete=*/false);
  const TowerAffiliation result = derive_affiliation(obs, TeamColor::BLUE);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "STRUCTURE_INCOMPLETE");
  EXPECT_EQ(result.scoring_team, TeamColor::UNKNOWN);
}

TEST_F(TowerAffiliationTest, OpponentBaseVsOpponentScoringAreSeparate)
{
  // our=RED：蓝塔基是对手塔基，蓝顶（纯蓝）也是对手得分。
  const TowerObservation obs =
    tower(TeamColor::BLUE, TeamColor::BLUE, UpFace::PURE_BLUE, true);
  const TowerAffiliation result = derive_affiliation(obs, TeamColor::RED);
  EXPECT_TRUE(result.is_opponent_base);
  EXPECT_TRUE(result.is_opponent_scoring);

  // 但塔基蓝 + 顶纯红：塔基是对手，得分是本队（红）。
  const TowerObservation obs2 =
    tower(TeamColor::BLUE, TeamColor::BLUE, UpFace::PURE_RED, true);
  const TowerAffiliation result2 = derive_affiliation(obs2, TeamColor::RED);
  EXPECT_TRUE(result2.is_opponent_base);
  EXPECT_FALSE(result2.is_opponent_scoring);  // 得分是本队
}
}  // namespace
