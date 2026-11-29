#pragma once
#include <nvwa_common/tower_repair_policy.hpp>
#include <cstdint>
namespace nvwa {
struct RepairEventIdentity {
  int tower=0;
  uint64_t reference=0,event=0;
  std::string id;
};
inline bool validRepairEvent(const RepairEventIdentity& e){
  return e.tower>=1&&e.tower<=8&&e.reference&&e.event&&
    e.id==std::to_string(e.tower)+":"+std::to_string(e.reference)+":"+std::to_string(e.event)+":TOP_FLIPPED";
}
inline bool validRepairRecipe(int tower,uint64_t reference,uint64_t event,const std::string& action,
    const std::string& identity,const std::string& target){
  return tower>=1&&tower<=8&&reference&&event&&
    (action=="FLIP_90_CANDIDATE"||action=="FLIP_180_CANDIDATE")&&
    (target=="RED_UP"||target=="BLUE_UP")&&
    identity=="repair:"+std::to_string(tower)+":"+std::to_string(reference)+":"+std::to_string(event)+":"+action;
}
inline bool repairAngleMatches(const std::string& action,double angle){
  return std::isfinite(angle)&&((action=="FLIP_90_CANDIDATE"&&std::abs(angle-1.5707963267948966)<1e-6)||
    (action=="FLIP_180_CANDIDATE"&&std::abs(angle-3.141592653589793)<1e-6));
}
inline bool currentRepairEvent(const RepairEventIdentity& e,const TowerFact& ref,
    const TowerFact& obs,uint64_t current_event,bool unresolved,double now){
  if(!validRepairEvent(e)||ref.tower_id!=e.tower||ref.version!=e.reference||current_event!=e.event||
     !unresolved||!std::isfinite(now)||!std::isfinite(obs.stamp_s)||obs.stamp_s<=0||
     obs.stamp_s>now||now-obs.stamp_s>1.5)return false;
  const auto a=repairSuggestion(ref,obs,true,true);
  return a=="FLIP_90_CANDIDATE"||a=="FLIP_180_CANDIDATE";
}
}
