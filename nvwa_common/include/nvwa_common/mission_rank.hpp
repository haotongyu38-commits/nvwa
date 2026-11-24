#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>
namespace nvwa {
struct MissionCandidate {
  std::string task,identity;
  int target_id=-1;
  double expected_score=0,success_probability=0,travel_s=0,operation_s=0;
  bool legal=false,evidence_fresh=false,reachable=false,hardware_ready=false;
};
struct MissionRank { MissionCandidate candidate;double utility=0; };
// All scores/times must come from an approved configuration or measurements.
// No default rulebook, no automatic permission to move.
inline std::optional<MissionRank> rankMission(const std::vector<MissionCandidate>& items,
    double remaining_s,double reserve_s,bool localization_valid,bool safe_to_start){
  if(!localization_valid||!safe_to_start||!std::isfinite(remaining_s)||
     !std::isfinite(reserve_s)||reserve_s<0||remaining_s<=reserve_s)return std::nullopt;
  std::optional<MissionRank> best;
  for(const auto& c:items){
    if(c.task.empty()||c.identity.empty()||c.target_id<0||!c.legal||!c.evidence_fresh||
       !c.reachable||!c.hardware_ready||!std::isfinite(c.expected_score)||c.expected_score<=0||
       !std::isfinite(c.success_probability)||c.success_probability<=0||c.success_probability>1||
       !std::isfinite(c.travel_s)||c.travel_s<0||!std::isfinite(c.operation_s)||c.operation_s<=0)continue;
    const double time=c.travel_s+c.operation_s;
    if(!std::isfinite(time)||time>remaining_s-reserve_s)continue;
    const double utility=c.expected_score*c.success_probability/time;
    if(!std::isfinite(utility))continue;
    if(!best||utility>best->utility||(utility==best->utility&&c.identity<best->candidate.identity))
      best=MissionRank{c,utility};
  }
  return best;
}
}
