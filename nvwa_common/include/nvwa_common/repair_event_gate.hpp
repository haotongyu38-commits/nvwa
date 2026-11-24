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
inline bool currentRepairEvent(const RepairEventIdentity& e,const TowerFact& ref,
    const TowerFact& obs,uint64_t current_event,bool unresolved,double now){
  if(!validRepairEvent(e)||ref.tower_id!=e.tower||ref.version!=e.reference||current_event!=e.event||
     !unresolved||!std::isfinite(now)||!std::isfinite(obs.stamp_s)||obs.stamp_s<=0||
     obs.stamp_s>now||now-obs.stamp_s>1.5)return false;
  const auto a=repairSuggestion(ref,obs,true,true);
  return a=="FLIP_90_CANDIDATE"||a=="FLIP_180_CANDIDATE";
}
}
