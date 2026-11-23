// 敌我塔归属（M5）：把塔基/中段颜色与得分归属分开。
//
// 规则要点（3.5.6 / 3.5.7 / 8.1.4 / 术语 13）
// ---------------------------------------------
// * 塔基/中段是 350 纯色件，侧面颜色直接给出 `foundation_team` / `middle_team`；
// * 塔顶 4 侧面半红半蓝、2 顶面一红一蓝；**得分归属只由朝上的纯色顶面决定**；
// * 混色面朝上 / 顶面被遮挡 -> `scoring_team=UNKNOWN`，**不能拿塔基颜色补值**；
// * `is_opponent_base`（对手塔基）与 `is_opponent_scoring`（对手得分）是两个事实，
//   蓝塔基 + 红顶面可能给红队得分，不能"看到蓝塔基就决定翻"。
//
// 本模块是纯函数，不含 ROS，可在无 ROS 环境单测。
#pragma once

#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

common::TowerAffiliation derive_affiliation(
  const common::TowerObservation & tower, common::TeamColor our_team);
}  // namespace nvwa::perception
