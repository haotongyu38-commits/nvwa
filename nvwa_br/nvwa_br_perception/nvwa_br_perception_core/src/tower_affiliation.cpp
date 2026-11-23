#include "nvwa_br_perception_core/tower_affiliation.hpp"
namespace nvwa::perception
{
  common::TowerAffiliation derive_affiliation(
      const common::TowerObservation &tower, common::TeamColor our_team)
  {
    common::TowerAffiliation affiliation;
    affiliation.slot_id = tower.slot.id;
    affiliation.foundation_team = tower.foundation_team;
    affiliation.middle_team = tower.middle_team;
    affiliation.frame_id = "base_link";
    affiliation.stamp_s = tower.stamp_s;
    affiliation.confidence = tower.confidence;

    // 塔顶朝上的纯色面 -> 队伍色；混色/未知 -> UNKNOWN。
    affiliation.top_face_team =
        common::usable_for_scoring(tower.top_face)
            ? common::up_face_color(tower.top_face)
            : common::TeamColor::UNKNOWN;

    // 得分归属：**只有结构完整且顶面纯色可见**才可判定；否则 UNKNOWN（不拿塔基色补）。
    affiliation.scoring_team =
        (tower.structurally_complete && affiliation.top_face_team != common::TeamColor::UNKNOWN)
            ? affiliation.top_face_team
            : common::TeamColor::UNKNOWN;

    // 对手判定（事实，不是动作）：塔基对手色 vs 得分归属对手色。
    affiliation.is_opponent_base =
        affiliation.foundation_team != common::TeamColor::UNKNOWN &&
        affiliation.foundation_team != our_team;
    affiliation.is_opponent_scoring =
        affiliation.scoring_team != common::TeamColor::UNKNOWN &&
        affiliation.scoring_team != our_team;

    if (!tower.structurally_complete)
    {
      affiliation.valid = false;
      affiliation.reason = "STRUCTURE_INCOMPLETE";
      return affiliation;
    }
    if (affiliation.top_face_team == common::TeamColor::UNKNOWN)
    {
      affiliation.valid = false;
      affiliation.reason = "TOP_FACE_UNKNOWN";
      return affiliation;
    }
    affiliation.valid = true;
    return affiliation;
  }
} // namespace nvwa::perception
